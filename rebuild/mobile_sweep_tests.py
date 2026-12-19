"""CPU-only adversarial physics tests. Test solids never feed acquisition."""
import hashlib
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np
import trimesh

from .mobile_physics import drive, scene, check_route, _depth_captions
from .mobile_sweep import MotionEvidence, Sweep, _first_blocked
from .mobile_profiles import SAFETY,REFERENCE,describe
from .mobile_tests import DIE


def obstacle(position, yaw=0.):
    with TemporaryDirectory() as tmp:
        path=Path(tmp)/'thin.stl'
        solid=trimesh.creation.box((.0001,.003,.0003))
        solid.apply_translation(position)
        solid.export(path)
        m,d=scene(path,(0.,0.),yaw,fixtures=False)
    return m,d,Sweep(m,d)


def stopped_controller(m,d,g,profile=REFERENCE):
    # Hold zero commands during a short inertial coast. No map or depth
    # input is required for a collision before the next 10 Hz update.
    explorer=SimpleNamespace(map=SimpleNamespace(observe=lambda *a,**k:None,stats=dict),
                             log=[],jobs=[],looks=[],veto=np.zeros(0))
    report,stream={'evidence':{},'mobile_profile':profile},io.BytesIO()
    drive(m,d,[],[],[0.,0.,0.],report,limit=.1,explorer=explorer,guard=g,motion_file=stream)
    return report,stream.getvalue()


class SweepTests(unittest.TestCase):
    def test_depth_captions_follow_run_selection(self):
        for key,variant in ((REFERENCE,'D435'),(SAFETY,'D435f')):
            labels=_depth_captions(key)
            self.assertEqual(set(labels),{'inspection','limitation','mode'})
            for text in labels.values():
                self.assertIn(variant,text.split())
            with TemporaryDirectory() as tmp:
                out=Path(tmp)
                (out/'run.json').write_text(json.dumps(dict(mobile_profile=key)))
                record={'path':[]}
                check_route(DIE,out,record)
                self.assertIn(labels['limitation'],record['limitations'])

    def test_thin_pass_through(self):
        # Two 0.1 mm features. Both ends and the halfway point are clear.
        a=trimesh.creation.box((.0001,.02,.02))
        b=trimesh.creation.box((.0001,.2,.2))
        def motion(u):
            return np.asarray(a.vertices)+[.0017*(u-.37),0,0]
        for u in (0.,.5,1.):
            self.assertGreater(abs(motion(u)[:,0]).min(),.00005)
        stats={'ipc_queries':0}
        result=_first_blocked(motion,np.asarray(a.faces),
                              (np.asarray(b.vertices),np.asarray(b.faces)),0.,.005,stats)
        self.assertTrue(result[-1],result)
        self.assertGreater(stats['ipc_queries'],0)
        self.assertAlmostEqual(result[2],.37-.0001/.0017,delta=.0002)

    def test_rolling_stop_and_trace(self):
        m,d,g=obstacle((.338,.001,.69587))
        d.qvel[0]=.35
        self.assertEqual(g.launch(d),[])
        report,raw=stopped_controller(m,d,g)
        self.assertEqual(report['status'],'Swept collision stop')
        event=report['collisions'][0]
        self.assertEqual(event['parts'],['mobile_top','object'])
        self.assertTrue(0 < d.time <= event['time'] < .005)
        self.assertLessEqual(np.ptp(event['interval_s']),1.1e-6)
        self.assertAlmostEqual(event['xyz'][0],.33795,places=6)
        self.assertLess(d.qpos[0],.000551)
        self.assertEqual(report['sweep']['intervals'],1)
        trace=report['sweep']['trace']
        self.assertEqual(hashlib.sha256(raw).hexdigest(),trace['sha256'])
        self.assertEqual(len(raw),2*MotionEvidence.row.size)
        self.assertEqual(MotionEvidence.row.unpack_from(raw,73)[-1],3)

    def test_curved_corner_sweep_both_ends_clear(self):
        # A chord between the two corner locations cuts inside the turn.
        m,d,g=obstacle((0.,.424,.69587),np.deg2rad(33.))
        a=d.qpos.copy()
        self.assertFalse(g.launch(d))
        d.qpos[2]=np.deg2rad(37.)
        mj.mj_forward(m,d)
        self.assertFalse(g.launch(d))
        events,holds,fraction=g.check(a,d.qpos,0.,2.1)
        self.assertFalse(holds)
        self.assertEqual(events[0]['parts'],['mobile_top','object'])
        self.assertTrue(.45 < fraction < .5)

    def test_near_miss_and_solver_failure(self):
        m,d,g=obstacle((.338,.001,.69587))
        end=d.qpos.copy()
        end[0]=.0004
        self.assertEqual(g.check(d.qpos,end,0.,.005),([],[],1.))
        self.assertEqual(g.stats['near_intervals'],1)
        end[0]=.0017
        with patch('rebuild.mobile_sweep._chord_clear',side_effect=MemoryError('test only')):
            events,holds,stop=g.check(d.qpos,end,0.,.005)
        self.assertFalse(events)
        self.assertFalse(holds[0]['confirmed'])
        self.assertEqual(stop,0.)

    def test_clear_trace_includes_last_interval(self):
        m,d=scene(DIE,(-36.,0.),0.,fixtures=False)
        g=Sweep(m,d)
        self.assertEqual(g.stats['moving'],12)
        self.assertIn('mobile_imu',[p[0] for p in g.mobile])
        self.assertGreater(g.stats['deck_faces'],0)
        d.qvel[3:]=[1.,-1.,1.,-1.]
        report,raw=stopped_controller(m,d,g)
        self.assertEqual(report['sweep']['intervals'],20)
        self.assertEqual(len(raw),21*73)
        self.assertAlmostEqual(d.time,.1)
        self.assertFalse(report.get('collisions'))
        self.assertTrue(all(row[-1]==1 for row in MotionEvidence.row.iter_unpack(raw[73:])))

    def test_safety_bundle_and_read_only_replay(self):
        from . import p40_trial
        from .mobile_sweep_audit import audit
        from .mobile_scan_sensor import from_report
        from .verify_bundle import verify_trace
        from .engine_scene import world_mesh
        self.assertNotIn('filter_mesh',describe(REFERENCE))
        self.assertEqual(from_report({'mobile_profile':SAFETY})['variant'],'D435f')
        seats={}
        m,d=scene(DIE,(-36.,0.),.004,layout='trial-p40-gst',support_audit=seats,
                  mobile_profile=SAFETY)
        self.assertTrue(seats['verified'])
        self.assertEqual(len(seats['planned_seating']),48)
        g=Sweep(m,d)
        self.assertEqual(g.stats['moving'],13)
        self.assertEqual(g.stats['stationary'],418)
        self.assertFalse(g.launch(d))
        geom=m.geom('mobile_rgbd_nir').id
        v,_=world_mesh(m,d,geom)
        body=d.body('mobile_kairos')
        local=(v-body.xpos)@body.xmat.reshape(3,3)+[0.,0.,.127]
        expected=np.array(describe(SAFETY)['filter_mesh']['vertices'])
        np.testing.assert_allclose(local.min(0),expected.min(0),atol=1e-7)
        np.testing.assert_allclose(local.max(0),expected.max(0),atol=1e-7)
        d.qvel[:]=[.24,0.,.2,2.,-2.,2.,-2.]
        report,raw=stopped_controller(m,d,g,SAFETY)
        self.assertEqual(report['sensing']['mode'],_depth_captions(SAFETY)['mode'])
        stats=report['sweep']['attempted_motion']
        self.assertLessEqual(max(stats['max_acceleration'][3:]),10.000001)
        self.assertGreaterEqual(min(stats['min_acceleration'][3:]),-10.000001)
        fixed=dict(mobile_profile=SAFETY,layout='trial-p40-gst',native_seed=42017,
                   stations=[dict(id=i) for i in [*range(1,10),*range(11,18)]],
                   model=p40_trial.MODEL)
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            (out/'mobile-physics-motion.bin').write_bytes(raw)
            (out/'mobile-physics-seating.json').write_text(json.dumps(seats))
            (out/'run.json').write_text(json.dumps(fixed))
            (out/'mobile.json').write_text(json.dumps(report))
            self.assertEqual(verify_trace(out,report)['codes'],[1,20,0,0,0])
            check=audit(out,DIE)
            self.assertTrue(check['all_intervals_checked'])
            self.assertFalse(check['collisions'] or check['holds'])


if __name__ == '__main__':
    unittest.main()
