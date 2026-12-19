"""Small hardware-only tests. No input object, ground-truth clouds or evaluator."""
import unittest
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from . import hardware as hw


class FixedTests(unittest.TestCase):
    def test_layout(self):
        st = hw.stations()
        self.assertEqual([s['id'] for s in st],list(range(1,10)))
        self.assertEqual([s['id'] for s in st if s['inverted']],[9])
        self.assertEqual([s['xyz'][2] for s in st],[1.178]*4+[14.178]*4+[30.])
        st[0]['xyz'][0]=0
        self.assertEqual(hw.stations()[0]['xyz'][0],39.2)
        self.assertEqual(len(hw.station_subset('upright')),8)
        self.assertEqual(len(hw.station_subset('floor')),4)

    def test_config_is_pose_free(self):
        cfg = hw.sensor_config()
        self.assertNotIn('xyz',str(cfg))
        self.assertEqual(cfg['range_m'],[.5,150.])
        self.assertEqual(cfg['fov_deg']['elevation'],[-60,90])
        for key,(cols,rows) in cfg['profiles'].items():
            self.assertEqual(cols*int(key.split('/')[1]),40960)
            self.assertEqual(rows,round(cols*150/360))
        a,b = hw.fov_segments(),hw.fov_segments(True)
        np.testing.assert_allclose(a*[1,-1,-1],b)
        self.assertAlmostEqual(a[:,:,2].min(),-np.sqrt(.75))
        self.assertAlmostEqual(b[:,:,2].min(),-1.)

    def test_energy(self):
        power = hw.acquisition_budget('1/32')
        self.assertEqual(power['parallel_scan_w'],288)
        self.assertIsNone(power['duration_s'])
        self.assertIsNone(power['remaining_wh_per_head'])
        self.assertAlmostEqual(hw.acquisition_budget('1/4',scan_s=3600)['remaining_wh_per_head'],65.9)
        self.assertTrue(hw.acquisition_budget('1/8',scan_s=11100)['exhaustion'])
        self.assertTrue(hw.acquisition_budget('1/8',scan_s=240,initial_wh=0)['exhaustion'])
        with self.assertRaises(ValueError):
            hw.acquisition_budget('1/1',scan_s=3)

    def test_mesh_and_mujoco(self):
        parts = hw.head_meshes()
        points = np.concatenate([t.reshape(-1,3) for _,_,t in parts])
        np.testing.assert_allclose(np.ptp(points,axis=0),[.230,.103,.183],atol=1e-6)
        root = ET.fromstring('<mujoco><worldbody/></mujoco>')
        files = hw.add_scanners(root)
        model = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'), assets=files)
        self.assertEqual(model.ngeom,45)
        data = mj.MjData(model)
        mj.mj_forward(model,data)
        for s in hw.stations():
            body=data.body('S%02d'%s['id'])
            np.testing.assert_allclose(body.xpos,s['xyz'])
            self.assertAlmostEqual(body.xmat[8],-1 if s['inverted'] else 1)
        # A ray from S01 to S03 must hit the other scanner, never S01.
        gid = np.zeros(1,dtype=np.int32)
        dist = mj.mj_ray(model,data,data.body('S01').xpos,np.array([-1.,0,0]),
                         None,True,model.body('S01').id,gid)
        self.assertTrue(78.2 < dist < 78.4,dist)
        self.assertEqual(model.geom_bodyid[gid[0]],model.body('S03').id)

    def test_physical_transform_and_contact(self):
        p = [0.,0.,1.]
        R = Rotation.from_euler('xyz',[.001,.002,.003]).as_matrix()
        a,b,f = hw.mjcf_parts([(1,p,R),(2,[.15,0.,1.],R)])
        model=mj.MjModel.from_xml_string(f'<mujoco><asset>{a}</asset><worldbody>{b}</worldbody></mujoco>',assets=f)
        d=mj.MjData(model)
        mj.mj_forward(model,d)
        np.testing.assert_allclose(d.body('S01').xmat.reshape(3,3),R,atol=1e-10)
        dist=mj.mj_geomDistance(model,d,model.geom('S01_shell').id,model.geom('S02_shell').id,1.,None)
        self.assertLess(dist,0)


if __name__ == '__main__':
    unittest.main()
