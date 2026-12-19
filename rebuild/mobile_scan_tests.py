"""Offline checks of mobile evidence, independent of the planner and UI."""
import ast
import inspect
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from . import mobile_scan, mobile_scan_registration, mobile_scan_windows, mobile_scan_refine
from .engine import run_scan
from .engine_tests import test_piece
from .mobile_physics import scene
from .mobile_scan import MobileScanner, digest, read_ply
from .mobile_scan_registration import deproject,world
from .mobile_scan_sensor import Exposure, FX,FY,H,W, pixels, vectors


class MobileScanTests(unittest.TestCase):
    def test_boundary(self):
        for module in (mobile_scan_registration,mobile_scan,mobile_scan_refine,mobile_scan_windows):
            tree = ast.parse(inspect.getsource(module))
            for node in ast.walk(tree):
                if isinstance(node,ast.Attribute):
                    self.assertNotIn(node.attr,('body','xmat','xpos','geom','mesh','sensordata',
                                                 'qpos','mesh_vert','geom_xpos','mj_multiRay'))
                if isinstance(node,ast.ImportFrom):
                    self.assertNotIn(node.module,('mobile_physics','engine_scene','evaluate','mobile_pair'))
        p = np.array([W*H//2+W//2])
        obs = deproject(p,np.array([1000]))
        with patch('builtins.open',side_effect=AssertionError):
            a,b = [world(obs,(x,0.,0.)) for x in (0.,.1)]
        np.testing.assert_allclose(b-a,[[.1,0,0]],atol=1e-9)

    def test_window_rejection(self):
        # No observations means no correction, even with a complete pose history.
        frames=[dict(t=i,odometry=[float(i),0.,0.]) for i in range(21)]
        odom=np.asarray([f['odometry'] for f in frames])
        result=mobile_scan_windows.window_fit(frames,list(range(len(frames))),odom,
            np.arange(len(frames)),lambda i:None,lambda i:self.fail('No depth expected'))
        self.assertFalse(result['accepted'])
        self.assertEqual(result['held_out'],0)
        self.assertEqual(result['odometry_frames'],len(frames))
        self.assertTrue(all(f['estimate']==f['odometry'] for f in frames))

    def test_support_envelope(self):
        # Geometry-only unit check of an isolated local equipment envelope.
        # No source-object geometry, simulated measurements or station layout.
        from research.industrial.p40_gst import support_meshes
        stations=[dict(xyz=[5.*i,0.,0.]) for i in range(16)]
        report=dict(stations=stations,model='Leica ScanStation P40',
                    acquisition=dict(fixture_margin_m=.01,support_check='physics-seating.json'))
        vertices=np.vstack([tri.reshape(-1,3) for _,_,tri in support_meshes()])
        for name in ('trial-p40-gst','trial-p40-gst-multi'):
            mask=mobile_scan_registration.SupportFilter(dict(report,layout=name))
            self.assertFalse(mask.keep(vertices,final=True).any())
            self.assertFalse(mask.keep(vertices+[.5,0,0]).any())
            self.assertTrue(mask.keep(np.array([[0.,2.,-.8]])).all())
        with self.assertRaises(ValueError):
            mobile_scan_registration.SupportFilter(dict(report,layout='trial-p40-gst',stations=[]))
        plain=mobile_scan_registration.SupportFilter(dict(layout='trial-p40'))
        self.assertTrue(plain.keep(vertices).all())

    def test_grid(self):
        self.assertEqual((W,H),(1280,720))
        np.testing.assert_allclose(np.rad2deg(2*np.arctan([W/(2*FX),H/(2*FY)])),[87,58])
        v = vectors(np.array([0,W*H-1]))
        self.assertTrue((v[0,1:]>0).all() and (v[1,1:]<0).all())
        np.testing.assert_allclose(v[0,1:],-v[1,1:])

    def test_live_measurements(self):
        with TemporaryDirectory() as tmp:
            out=Path(tmp)
            obj=out/'piece.stl'
            obj.write_bytes(test_piece(1.7,0.,.38,.5).export(file_type='stl'))
            run_scan(obj,out)
            original=digest(out/'scan.ply')
            model,data=scene(obj,[0.,0.],0.)
            scanner=MobileScanner(model,data,out)
            q=[.014,-.008,.004]
            a=scanner.capture(0.,q)
            self.assertGreater(a['added'],0)
            self.assertIsNone(scanner.capture(.1,q))
            b=scanner.capture(.5,q,force=True)
            self.assertGreater(b['added'],0)
            for frame in (a,b):
                self.assertEqual(frame['rays'],1280*720)
                self.assertEqual(frame['stride'],1)
                self.assertEqual(digest(out/frame['depth_file']),frame['depth_sha256'])
            self.assertEqual(scanner.last_depth_mm.shape,(720,1280))
            self.assertEqual(scanner.last_depth_mm.dtype,np.uint16)
            self.assertEqual(scanner.last_local_xyz.shape,(b['valid'],3))
            self.assertLessEqual(len(b['points']),512)
            self.assertEqual(b['estimate'],q)
            self.assertEqual(scanner.close(),scanner.close())
            self.assertEqual(digest(out/'scan.ply'),original)
            report=json.loads((out/'fusion.json').read_text())
            mobile=read_ply(out/'mobile.ply')
            self.assertEqual(len(mobile),a['added']+b['added'])
            np.testing.assert_array_equal(read_ply(out/'merged.ply'),
                                          np.vstack((read_ply(out/'scan.ply'),mobile)))
            with np.load(out/'mobile_evidence.npz',allow_pickle=False) as ev:
                for frame in report['frames']:
                    i=frame['start']
                    sl=slice(i,i+frame['added'])
                    depth=ev['depth_mm'][sl]
                    raw=np.load(out/frame['depth_file'],allow_pickle=False)
                    np.testing.assert_array_equal(raw.ravel()[ev['pixel'][sl]],depth)
                    self.assertTrue(((depth>=300)&(depth<=3000)).all())
                    point=world(deproject(ev['pixel'][sl],depth),frame['estimate'])
                    np.testing.assert_array_equal(point.astype('<f4'),mobile[sl])
            # No-motion hold still preserves the fixed cloud and gives a valid empty mobile file.
            with TemporaryDirectory() as empty:
                dest=Path(empty)
                for name in ('run.json','scan.ply'):
                    (dest/name).write_bytes((out/name).read_bytes())
                self.assertEqual(MobileScanner(model,data,dest).close()['mobile_points'],0)
                self.assertEqual(len(read_ply(dest/'mobile.ply')),0)
                np.testing.assert_array_equal(read_ply(dest/'merged.ply'),read_ply(out/'scan.ply'))

    def test_occlusion_noise_and_range(self):
        with TemporaryDirectory() as tmp:
            obj=Path(tmp)/'piece.stl'
            center = pixels(4)[85:95,155:165]
            for distance in (.45,1.6,4.2):
                obj.write_bytes(test_piece(distance,0.,.38,.10).export(file_type='stl'))
                m,d=scene(obj,[0.,0.],0.,fixtures=False)
                a=Exposure(m,d).read(center)
                if distance==1.6:
                    z=a[a>0]
                    self.assertGreater(len(z),30)
                    self.assertGreater(z.std(),3.)
                    self.assertAlmostEqual(z.mean(),1181.5,delta=30.)
                    self.assertFalse(np.array_equal(a,Exposure(m,d,seed=111).read(center)))
                else:
                    self.assertFalse(a.any())


if __name__=='__main__':
    unittest.main()
