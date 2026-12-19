"""Small CPU-only Release 08 robot regressions. Never opens an aircraft or a score."""
import math
import tempfile
from pathlib import Path
import unittest

import mujoco as mj
import numpy as np
import trimesh

from .mobile_physics import scene
from .mobile_profiles import SAFETY
from .r08_guard import wrist_clearance
from .r08_motion import Motion
from .r08_mount import attach, TOOL_T_OPTICAL
from .r08_robot import build, Robot, add_arm, STOW, set_q, LIMIT, OPTICAL, MOVEJ_A, MOVEJ_V


class ArmChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.planner = Robot(tool=attach,tool_T_optical=TOOL_T_OPTICAL)
        cls.model,cls.data=build(tool=attach,driven=True)

    def setUp(self):
        mj.mj_resetData(self.model,self.data)
        set_q(self.model,self.data,STOW)
        mj.mj_forward(self.model,self.data)

    def test_sites(self):
        m,d=self.model,self.data
        self.assertEqual((m.nq,m.nu,d.ncon),(13,13,0))
        self.assertEqual(mj.mj_name2id(m,mj.mjtObj.mjOBJ_GEOM,'mobile_rgbd_nir'),-1)
        self.assertAlmostEqual(self.planner.payload_kg,1.17)
        for q in [STOW,STOW+[.2,.1,-.3,.77,-.4,.4]]:
            set_q(m,d,q)
            mj.mj_forward(m,d)
            t=self.planner.fk(q,[0,0,0],optical=True)
            np.testing.assert_allclose(t[:3,3],d.site(OPTICAL).xpos,atol=1.e-8)
            np.testing.assert_allclose(t[:3,:3],d.site(OPTICAL).xmat.reshape(3,3),atol=1.e-8)
        pose=[-.5,1.2,math.pi/3]
        t=self.planner.fk(STOW,pose,optical=True)
        sol=self.planner.ik(t,pose,seed=STOW+.01,optical=True)
        np.testing.assert_allclose(sol,STOW,atol=2.e-5)
        self.assertIsNone(self.planner.ik(t,[20.,-20.,0.],optical=True))
        self.assertGreater(self.planner.uncertainty(STOW,.01,.002)[0],.01)
        with self.assertRaises(ValueError):
            Robot().fk(STOW,pose,optical=True)

    def test_roll(self):
        a=wrist_clearance(self.model,self.data)
        self.assertGreater(a['min_clearance_m'],0.)
        invalid=STOW.copy()
        invalid[-1]=math.radians(120)
        with self.assertRaises(ValueError):
            self.planner.fk(invalid,[0.,0.,0.])

    def test_safety(self):
        v=Motion(self.model,self.data)
        for _ in range(30):
            self.assertEqual(v.travel([.2,.04,.18],0.)['status'],'OK')
        for _ in range(40):
            self.assertEqual(v.travel([0,0,0],0.)['status'],'OK')
        self.assertTrue(v.stationary)
        self.assertEqual(v.stats['steps'],1400)
        self.assertEqual(v.stats['steps'],v.stats['intervals'])
        self.assertLessEqual(v.stats['peak_wheel_rad_s2'],10.0001)
        self.assertEqual(v.events,[])

    def test_round_trip(self):
        r=self.planner
        p=[0.,0.,0.]
        target=[2.,0.,1.3]
        q=r.aim(target,p)[0]
        forward=r.trajectory(STOW,q,p,[target])
        obstruction=r.fk(q,p,optical=True)[:3,3]
        self.assertEqual(r.trajectory(STOW,q,p,[obstruction])['status'],'HOLD')
        v=Motion(self.model,self.data)
        x=v.execute(forward)
        self.assertTrue(x['stationary'])
        self.assertEqual(v.travel([.1,0,0],0.)['status'],'HOLD')
        self.assertEqual(v.hold(1.5)['status'],'OK')
        self.assertEqual(v.execute(r.trajectory(x['q'],STOW,p,[target]))['status'],'OK')
        self.assertLessEqual(v.stats['peak_joint_rad_s2'],MOVEJ_A)
        self.assertLessEqual(v.stats['peak_joint_rad_s'],MOVEJ_V)
        self.assertEqual(v.events,[])
        self.assertEqual(v.stats['settled'],2)

    def test_thin_object(self):
        # Adversarial plate is an uploaded test object, never a robot proxy.
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'test.stl'
            trimesh.creation.box([.008,.25,.20]).apply_translation([.65,.23,.94]).export(path)
            m,d=scene(path,[0,0],0,fixtures=False,mobile_profile=SAFETY,
                      arm_builder=lambda root:add_arm(root,tool=attach))
        v=Motion(m,d)
        self.assertEqual(v.events,[])
        for _ in range(25):
            if v.travel([.12,0,0],0.)['status']=='HOLD':
                break
        self.assertTrue(v.events)
        e=v.events[0]
        self.assertTrue(e['confirmed'])
        self.assertEqual(e['parts'],['r08_mr130','object'])
        self.assertLess(e['step_s'][0],e['time'])
        self.assertLess(e['time'],e['step_s'][1])
        t=d.time
        self.assertEqual(v.travel([-.1,0,0],0.)['status'],'HOLD')
        self.assertEqual(d.time,t)


if __name__=='__main__':
    unittest.main()
