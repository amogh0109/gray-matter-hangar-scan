"""Bounded engineering checks on the optional Safety profile. No production writes."""
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from . import energy
from .mobile_physics import drive, scene, CONTROL_DT
from .mobile_profiles import SAFETY, describe
from .mobile_rig import SafetyRamp, ACCEL, SPEED, TEST, BASE, DT, TURN, add_robot, xml, CONFIG


class SafetyTrial(unittest.TestCase):
    def test_bounds_and_no_time_credit(self):
        with patch.dict(os.environ,{"GRAYMATTER_SAFETY_TRIAL":"1"}):
            os.environ.pop("GRAYMATTER_POWERED_DELAY_S",None)
            r=energy.preflight()
            b=r['mission_budget']
            self.assertEqual(r['status'],'HOLD_UNVERIFIED')
            self.assertFalse(r['actuation_authorized'])
            self.assertIsNone(b['known_powered_delay_s'])
            self.assertAlmostEqual(b['drive_limit_s'],171.68*3600/95-3246)
            self.assertEqual(len(b['packs']),17)
            self.assertEqual(len(b['packs']['rover']['powered_accessories']),4)
            self.assertEqual(b['automatic_charge_credit_wh'],0)
            self.assertEqual(r['checks']['rover_charge_time'],'unknown')
            self.assertFalse(b['rover_charge_verified'])
            for delay in ('-1','nan','x','inf','3259','43201'):
                os.environ['GRAYMATTER_POWERED_DELAY_S']=delay
                self.assertEqual(energy.preflight()['status'],'HOLD_FAILED')
            os.environ['GRAYMATTER_POWERED_DELAY_S']='12'
            observed=energy.preflight()['mission_budget']
            self.assertAlmostEqual(observed['drive_limit_s'],b['drive_limit_s']-12)
            self.assertEqual(observed['packs']['rover']['time_debit_s'],3258)
            self.assertEqual(energy.preflight(missions=3)['status'],'HOLD_FAILED')
            os.environ['GRAYMATTER_SAFETY_TRIAL']='0'
            self.assertEqual(energy.preflight()['status'],'HOLD_FAILED')
            os.environ.pop('GRAYMATTER_POWERED_DELAY_S')
            self.assertNotIn('mission_budget',energy.preflight())

    def test_tracking_brake_and_actor_limits(self):
        for extra in (0,CONFIG["payload_kg"]):
            with self.subTest(extra_mass_kg=extra):
                root=ET.fromstring('<mujoco/>')
                ET.SubElement(root,"option",timestep=str(DT),integrator="implicitfast")
                add_robot(root,[0,0],driven=True,mobile_profile=SAFETY)
                m=mj.MjModel.from_xml_string(xml(root))
                m.body(BASE).mass[0]+=extra  # linear inertia sensitivity only
                d=mj.MjData(m)
                mj.mj_setConst(m,d)
                original=m.actuator_forcerange.copy()
                ramp=SafetyRamp(m,d)
                self.assertTrue(np.all(np.abs(m.actuator_forcerange)<=np.abs(original)))
                v=[d.qvel.copy()]
                def hold(duration,x,y,w,heading=0.):
                    ramp.command(x,y,w,heading)
                    for _ in range(round(duration/DT)):
                        ramp.advance(m,d)
                        v.append(d.qvel.copy())
                hold(3.,SPEED,0.,TURN)
                np.testing.assert_allclose(d.qvel[:3],[ramp.speed,0.,TURN],atol=1e-5)
                start=d.qpos[:2].copy()
                hold(CONTROL_DT,SPEED,0.,TURN)
                hold(ramp.brake_s,0.,0.,0.)
                self.assertLess(np.linalg.norm(d.qpos[:2]-start),ramp.info['stopping_margin_m'])
                self.assertLess(np.linalg.norm(d.qvel[:2]),.005)
                self.assertLess(abs(d.qvel[2]),.012)
                for angle in np.arange(8)*math.pi/4:
                    hold(1.1,SPEED*math.cos(angle),SPEED*math.sin(angle),-TURN,angle)
                for x,y,w,heading in np.random.default_rng(1234).normal(size=(70,4)):
                    hold(.3,x,y,w,heading)
                acc=np.diff(v,axis=0)/DT
                self.assertLessEqual(max(np.linalg.norm(acc[:,:2],axis=1)),ACCEL+1e-6)
                self.assertLessEqual(max(abs(acc[:,2])),TEST['yaw_acceleration_rad_s2']+1e-6)
                self.assertLessEqual(abs(acc[:,3:]).max(),10+1e-6)
                self.assertLessEqual(np.linalg.norm(np.asarray(v)[:,:2],axis=1).max(),ramp.speed+1e-6)

    def test_budget_stop_and_independent_replay(self):
        # A CPU-only motion fixture with a straight test route. Real MuJoCo
        # support geometry, onboard sweeps and contacts. No camera or PLY.
        layout='trial-p40-gst'
        m,d=scene(Path(__file__).parents[1]/'public/challenges/die/die.stl',
                  (-36.,0.),0.,layout=layout,mobile_profile=SAFETY)
        path=np.array([[-36.+.1*i,0.] for i in range(31)])
        explorer=SimpleNamespace(map=SimpleNamespace(observe=lambda *a,**k:None,
            stats=dict,obstructed=lambda *a:False),jobs=[],log=[dict(outcome='in progress')],
            looks=[],veto=np.zeros(0),goal=None,choose=lambda *a:(path,0.))
        delay=energy.trial_budget(None,0.)['drive_limit_s']-6.
        budget=energy.trial_budget(delay,0.)
        report=dict(mobile_profile=SAFETY,mobile_hardware=describe(SAFETY),evidence={},
                    collisions=[],hull_stops=[],mission_budget=budget,replans=explorer.log)
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            with (out/'mobile-physics-motion.bin').open('wb') as fp:
                drive(m,d,path,[],[-36.,0.,0.],report,limit=budget['drive_limit_s'],
                      explorer=explorer,motion_file=fp)
            self.assertIn('all-powered',report['status'])
            self.assertTrue(report['motion_limits']['operational_caps_met'])
            self.assertLessEqual(report['duration_s'],6.)
            self.assertGreater(report['executed_distance_m'],.5)
            self.assertFalse(report['collisions'] or report['hull_stops'])
            self.assertLess(np.linalg.norm(d.qvel[:2]),.005)
            report['mission_budget']=energy.trial_budget(delay,report['duration_s'])
            # Test metadata only. No survey, fabricated cloud or archived files.
            p40=energy._inputs()[1]
            stub=dict(mobile_profile=SAFETY,layout=layout,model=p40['model'],profile='1/1',
                installed_ids=energy.IDS,acquisition=dict(batteries=p40['power'],
                sample_time_estimate_s=p40['timing']['scan_duration_s']))
            (out/'run.json').write_text(json.dumps(stub))
            (out/'mobile.json').write_text(json.dumps(report))
            with patch.dict(os.environ,{'GRAYMATTER_SAFETY_TRIAL':'0'}):
                audit=energy.audit(out)
            self.assertEqual(audit['status'],'HOLD_UNVERIFIED')
            self.assertEqual(audit['mission_budget'],report['mission_budget'])
            self.assertEqual(audit['checks']['operational_motion_caps'],'pass')
            self.assertEqual(energy.audit(out,missions=2)['status'],'HOLD_FAILED')
            report['mission_budget']['drive_s']=0.
            (out/'mobile.json').write_text(json.dumps(report))
            self.assertEqual(energy.audit(out)['status'],'HOLD_FAILED')
