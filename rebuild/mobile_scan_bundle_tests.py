"""Regression checks for motion-coupled measurement registration. No truth imports."""
import ast
import inspect
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import numpy as np
from scipy.spatial import cKDTree

from . import mobile_scan_bundle as bundle
from .mobile_scan import MobileScanner,digest,write_ply,read_ply
from .mobile_scan_sensor import pixels,Exposure,profile,from_report
from .mobile_scan_registration import (deproject,foreground,world,SupportFilter,interior)


class GraphTests(unittest.TestCase):
    def test_profile(self):
        with patch.dict(os.environ,GRAYMATTER_DEPTH_CAMERA='D435f'):
            self.assertEqual(from_report({})['variant'],'D435f')
            self.assertEqual(from_report({},replay=True)['variant'],'D435')
            self.assertEqual(from_report(dict(mobile_profile='rbkairos-reference-d435'))['variant'],'D435')
        filtered=from_report(dict(mobile_profile='rbkairos-safety-d435f'))
        self.assertEqual(filtered['variant'],'D435f')
        for key in ('resolution','fov_deg','range_m','sigma_floor_m','sigma_ratio','dropout'):
            self.assertEqual(filtered[key],profile('D435')[key])
        with self.assertRaises(ValueError):
            from_report(dict(mobile_profile='invalid'))

    def test_projector(self):
        # Optical bench numerical visibility test only. A narrow occluder
        # blocks the projector path independently of both imager sight lines.
        import mujoco as mj
        from .mobile_rig import CAMERA,BASE,RADIUS
        x,y,z=CAMERA
        model=mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
            <body name="{BASE}" pos="0 0 {RADIUS}"/>
            <geom type="box" size=".01 1 1" pos="{x+1.01} {y} {z}"/>
            <geom type="box" size=".001 .002 .2" pos="{x+.5} {y-.0145} {z}"/>
            </worldbody></mujoco>""")
        data=mj.MjData(model)
        mj.mj_forward(model,data)
        images=[]
        with patch.dict(os.environ,GMR_D435_CPU='1'):
            for name in ('D435','D435f'):
                exp=Exposure(model,data,sensor=profile(name))
                exp.mount_error[:]=0
                exp.pitch_error=exp.yaw_error=0.
                image=exp.full()
                self.assertEqual(image.shape,(720,1280))
                self.assertGreater(np.count_nonzero(image),500000)
                self.assertEqual(exp.projector_excluded>0,name=='D435f')
                print(name,'native',image.size,'valid',np.count_nonzero(image),
                      'projector exclusions',exp.projector_excluded,
                      'shadow test valid',np.count_nonzero(image[250:450,639:641]))
                images.append(image)
        self.assertGreater(np.count_nonzero(images[0][250:450,639:641]),350)
        self.assertFalse(images[1][250:450,639:641].any())

    def test_boundaries(self):
        tree=ast.parse(inspect.getsource(bundle))
        for node in ast.walk(tree):
            if isinstance(node,ast.Attribute):
                self.assertNotIn(node.attr,('xpos','qpos','xmat','geom','sensordata','mesh','body'))
            if isinstance(node,ast.ImportFrom):
                self.assertNotIn(node.module,('mobile_physics','engine_scene','evaluate','stream_eval'))
        self.assertFalse(bundle.eligible([{}]*17,[[1]]*17))
        self.assertTrue(bundle.eligible([{}]*18,[[1]]*18))
        self.assertFalse(bundle.eligible([{}]*161,[[1]]*161))
        self.assertFalse(bundle.eligible([{}]*18,[[1]]*17+[[]]))

    def test_motion(self):
        odom=np.array([[.1,.3,.2],[1.,.8,.1],[.2,.3,-.1]])
        t=np.array([1.,1.2,2.])
        q=odom+np.array([[.005,0.,.032],[0.,.1,.01],[.27,0.,0.]])
        mat,res=bundle.sparse_links(q,odom,t)
        for j,col in enumerate(np.eye(q.size)):
            a=bundle.sparse_links(q+1.e-7*col.reshape(q.shape),odom,t)[1]
            np.testing.assert_allclose((a-res)*1.e7,mat.toarray()[:,j],atol=1.e-5)
        check=np.array([[.03,.5],[.05,.49],[.045,.7]])
        old=np.array([[.029,1.],[.06,1.],[.050,1.]])
        good,ok,diag=bundle.qualify(q,odom,t,check,old)
        np.testing.assert_array_equal(good,[True,False,True])
        self.assertFalse(ok)
        self.assertGreater(diag['xy_flags'],0)
        from scipy.sparse import eye
        constrained=bundle.constrained(q,odom,t,eye(q.size))
        self.assertTrue(bundle.qualify(constrained,odom,t,check,old)[1])

    def test_index(self):
        with TemporaryDirectory() as parent:
            path=Path(parent)/'scan.ply'
            xyz=np.column_stack((np.arange(9000),np.zeros((9000,2))))
            write_ply(path,xyz)
            off=path.stat().st_size-12*len(xyz)
            groups=bundle.build_groups(path,len(xyz),off,digest(path),120)
            all_ids=np.concatenate(groups)[:,0]
            self.assertTrue(80<len(all_ids)<=120)
            self.assertEqual(len(np.unique(all_ids)),len(all_ids))
            with self.assertRaises(ValueError):
                bundle.build_groups(path,len(xyz),off,'wrong hash')

    def test_code_and_merge(self):
        from .verify_bundle import audit_retention
        with TemporaryDirectory() as parent:
            dest=Path(parent)
            fixed=np.array([[1.,2.,.4],[2.,1.,.5]],dtype='<f4')
            write_ply(dest/'scan.ply',fixed)
            (dest/'run.json').write_text(json.dumps(dict(stations=[],evidence_format='native',
                                                 mobile_profile='rbkairos-safety-d435f')))
            with patch('rebuild.mobile_scan.Exposure'):
                s=MobileScanner(None,None,dest)
            for i in range(18):
                s._stage(dict(t=i,odometry=[0.,0.,0.],detail_stride=1),
                         np.array([1,2]),np.array([1000,1000],np.uint16),filter_depth=False)
            ok=[dict(used=i!=7) for i in range(18)]
            result=(dict(accepted=True,version=bundle.VERSION),np.zeros((18,3)),ok)
            with patch.object(bundle,'register',return_value=result):
                report=s.close()
            with np.load(dest/'mobile_evidence.npz',allow_pickle=False) as ev:
                self.assertEqual(audit_retention(report,ev)['pose_uncertain'],2)
            self.assertEqual(report['mobile_points'],34)
            self.assertEqual(report['sensor'],'RealSense D435f')
            self.assertEqual(report['mobile_profile'],'rbkairos-safety-d435f')
            np.testing.assert_array_equal(np.vstack([fixed,read_ply(dest/'mobile.ply')]),
                                          read_ply(dest/'merged.ply'))

    @unittest.skipUnless(os.environ.get('GST_CAPTURE'),'Optional read-only full GST replay')
    def test_archive(self):
        from .verify_bundle import audit_retention
        root=Path(os.environ['GST_CAPTURE'])
        expected=Path(os.environ['GST_SELECTED'])
        base=json.loads((root/'fusion.json').read_text())
        report=json.loads((root/'run.json').read_text())
        ref=json.loads((expected/'fusion.json').read_text())
        s=MobileScanner.__new__(MobileScanner)
        s.frames,s.raw_pixel,s.raw_depth,s.reasons,s.pixel,s.depth=[],[],[],[],[],[]
        s.n=0
        s.out=root
        s.hash=base['sha256']['scan.ply']
        s.fixed_n=base['fixed_points']
        s.offset=(root/'scan.ply').stat().st_size-12*s.fixed_n
        support=SupportFilter(report)
        self.assertTrue(support.enabled)
        heads=cKDTree([a['xyz'] for a in report['stations']])
        self.assertEqual(len(heads.data),16)
        self.assertEqual(digest(root/'mobile_evidence.npz'),base['sha256']['mobile_evidence.npz'])
        with np.load(root/'mobile_evidence.npz',allow_pickle=False) as ev:
            audit_retention(base,ev)
            raw,z,codes=ev['raw_pixel'],ev['raw_depth_mm'],ev['reason']
        for f in base['frames']:
            file=root/f['depth_file']
            self.assertEqual(digest(file),f['depth_sha256'])
            image=np.load(file,allow_pickle=False)
            p,d,xyz=foreground(pixels(1),image,True)
            point=world(xyz,f['odometry'])
            keep=interior(point,heads)&support.keep(point)
            s._stage(dict(t=f['t'],odometry=f['odometry'],detail_stride=1),p[keep],d[keep])
        # Code 5 is applied after the trajectory solve. Restore those pixels
        # before repeating the quality check and require the same final mask.
        quality_codes=np.where(codes==5,0,codes)
        for arr,key in ((raw,s.raw_pixel),(z,s.raw_depth),(quality_codes,s.reasons)):
            np.testing.assert_array_equal(arr,np.concatenate(key))
        print('Recreated all native foreground and quality decisions',flush=True)
        fit=s._register(None)
        print(json.dumps(fit,indent=2,allow_nan=False),flush=True)
        self.assertTrue(fit['accepted'])
        if ref['trajectory_fit'].get('version')==bundle.VERSION:
            self.assertEqual(fit,ref['trajectory_fit'])
        self.assertEqual(s.n,ref['mobile_points'])
        with np.load(expected/'mobile_evidence.npz',allow_pickle=False) as ev:
            audit_retention(ref,ev)
            np.testing.assert_array_equal(ev['reason'],np.concatenate(s.reasons))
        self.assertEqual(digest(expected/'mobile.ply'),ref['sha256']['mobile.ply'])
        target=read_ply(expected/'mobile.ply')
        for f,g,p,d in zip(s.frames,ref['frames'],s.pixel,s.depth,strict=True):
            for key in ('start','added','odometry','estimate'):
                self.assertEqual(f[key],g[key])
            q=world(deproject(p,d),f['estimate']).astype('<f4')
            self.assertTrue(support.keep(q,final=True).all())
            np.testing.assert_array_equal(q,target[g['start']:g['start']+g['added']])
        print('Verified mobile XYZ',len(target),ref['sha256']['mobile.ply'],flush=True)
