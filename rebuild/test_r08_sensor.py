"""Bounded CPU checks on the manufacturer CAD and optical reference targets."""
import unittest
from unittest.mock import patch
from pathlib import Path
import tempfile
import json
from .r08_sensor import MR130,check_prior,recover,digest
from .r08_fixed import header
from .r08_robot import build
from .r08_registration import align, Reference
import xml.etree.ElementTree as ET
from rebuild.r08_mount import attach,TOOL_T_OPTICAL
import numpy as np,mujoco as mj
from rebuild.r08_optical import Exposure,slopes,CFG,W,H,local
def bench(z,occluder=False,mesh_target=False):
 root=ET.fromstring('<mujoco><compiler fusestatic="false"/><asset/><worldbody><body name="r08_tool0"/></worldbody></mujoco>')
 attach(root,root.find('.//body'))
 p=TOOL_T_OPTICAL[:3,3]+[0.,0.,z]
 if mesh_target:
  from itertools import product
  vertices=' '.join(str(x) for v in product((-.7,.7),(-.7,.7),(0.,.015)) for x in v)
  ET.SubElement(root.find('asset'),'mesh',name='plate',vertex=vertices)
  ET.SubElement(root.find('worldbody'),'geom',name='calibration_surface',type='mesh',mesh='plate',group='0',pos=' '.join(map(str,p)))
 else:
  ET.SubElement(root.find('worldbody'),'geom',name='calibration_surface',type='plane',group='0',pos=' '.join(map(str,p)),quat='0 1 0 0',size='2 2 .01')
 if occluder:
  ET.SubElement(root.find('worldbody'),'geom',name='screen',type='box',group='0',pos=' '.join(map(str,p-[0,0,z-.55])),size='.075 .075 .002')
 m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
 data=mj.MjData(m)
 mj.mj_forward(m,data)
 return m,data


def target_cloud(z):
    # Independent prior observation. No reference vertices, site transform or ray labels.
    grid=np.arange(H*W).reshape(H,W)[::12,::12].ravel()
    grid=grid[z.ravel()[grid]>0]
    return local(grid,z.ravel()[grid]).astype('<f4')


class Bench(unittest.TestCase):
    def test_production_mesh(self):
        m,d=bench(1.3,mesh_target=True)
        counts=[]
        multi=mj.mj_multiRay
        def checked(*args):
            counts.append(args[-2])
            return multi(*args)
        with self.assertWarns(RuntimeWarning):
            sensor=Exposure(m,d,backend='warp')
        with patch.object(mj,'mj_multiRay',checked):
            image,ledger=sensor.full()
        self.assertEqual(ledger['ray_engine'],'mujoco.mj_multiRay')
        self.assertEqual(ledger['backend'],'mujoco')
        self.assertEqual(sum(counts),W*H+ledger['receiver_in_range'])
        self.assertGreater(ledger['valid'],4800000)
        print('ray receipt',ledger,len(counts),sum(counts))

    def test_split_stream(self):
        from . import split_storage as split, merged_stream
        import hashlib
        m,d=bench(1.30)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            ref=np.arange(36,dtype='<f4').reshape(-1,3)
            (root/'scan.ply').write_bytes(header(len(ref))+ref.tobytes())
            (root/'run.json').write_text(json.dumps(dict(points=len(ref),stations=[])))
            s=MR130(m,d,root)
            # Isolate the volume bindings. Exercise actual stream hashing and chunk reads.
            with patch.object(split,'binding',return_value=root/'slot'), \
                 patch.object(split,'enabled',return_value=True), \
                 patch.object(split,'streaming',return_value=True), \
                 patch.object(split,'guard_pair'):
                record=s.close()
                self.assertFalse(record['materialized'])
                self.assertTrue(record['streamed'])
                with split.output(root,'merged.ply').open('rb') as f:
                    data=f.read()
                self.assertEqual(data,merged_stream.header(len(ref))+ref.tobytes())
                self.assertEqual(hashlib.sha256(data).hexdigest(),record['sha256']['merged.ply'])

    def test_weak_plane(self):
        # One flat patch cannot resolve tangential motion with a loose prior.
        grid=np.mgrid[-.35:.35:.005,-.28:.28:.005].reshape(2,-1).T
        face=np.column_stack((grid,np.full(len(grid),1.30)))
        class Plane:
            def patch(self,*_):
                return face
        _,gate=align(face,Plane(),np.eye(4),.04,.02)
        self.assertFalse(gate['accepted'])
        self.assertEqual(gate['reason'],'poorly constrained residual pose')

    def test_optics(self):
        v=slopes().reshape(H,W,2)
        extents=np.ptp(v,axis=(0,1))*1.30
        np.testing.assert_allclose(extents,[.790,.650],atol=.025)
        self.assertTrue(np.all(np.diff(v[:,:,0],axis=1)>0))
        self.assertTrue(np.all(np.diff(v[:,:,1],axis=0)>0))
        self.assertEqual(W*H,5013504)
        print('field at focus m',extents)

    def test_range_shadow(self):
        for depth,shade in [(.70,False),(1.30,True),(2.85,False)]:
            model,data=bench(depth,shade)
            im,ledger=Exposure(model,data).full()
            print(depth,ledger)
            self.assertEqual(im.shape,(2048,2448))
            if shade:
                self.assertGreater(ledger['receiver_in_range']-ledger['projector_visible'],100000)
                self.assertEqual(im[H//2,W//2],0)
            else:
                self.assertEqual(ledger['valid'],0)
            self.assertEqual(model.geom('r08_mr130').group[0],3)

    def test_robot_optics(self):
        m,d=build(tool=attach)
        e=Exposure(m,d)
        self.assertEqual(m.site(e.idx).name,'mr130_optical')
        np.testing.assert_allclose(m.site_pos[e.idx],TOOL_T_OPTICAL[:3,3])
        d.qvel[:]=1.
        import mujoco as mj
        mj.mj_forward(m,d)
        with self.assertRaisesRegex(RuntimeError,'not stationary'):
            e.full()

    def test_measured_fusion(self):
        m,d=bench(1.30)
        im,ledger=Exposure(m,d,seed=300).full()
        ref=target_cloud(im)
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'scan.ply').write_bytes(header(len(ref))+ref.tobytes())
            (root/'run.json').write_text(json.dumps(dict(points=len(ref),stations=[])))
            s=MR130(m,d,root)
            T=np.eye(4)
            T[2,3]=.007
            self.assertFalse(s.capture(1,T,.5,.005,.002)['accepted'])
            rec=s.capture(2,T,1.,.005,.002)
            print('ICP',rec)
            self.assertTrue(rec['accepted'])
            self.assertLess(rec['held_after_mm'],rec['held_before_mm'])
            ids=np.load(root/'mr130'/rec['pixels'])
            z=np.load(root/'mr130'/rec['depth'])
            self.assertTrue(np.all(ids[1:]>ids[:-1]))
            for i in range(0,len(ids),250000):
                tile=slice(i,i+250000)
                xyz=recover(ids[tile],z,np.array(rec['estimated_world_T_camera']))
                np.testing.assert_array_equal(s.last_world_xyz[tile],xyz)
            far=np.eye(4)
            far[0,3]=3
            rejected=s.capture(4,far,1.,.005,.002)
            self.assertFalse(rejected['accepted'])
            self.assertEqual(len(s.last_world_xyz),0)
            with self.assertRaises(ValueError):
                s.capture(4.1,T,1.,.005,.002)
            out=s.close()
            self.assertEqual(out['mobile_points'],len(ids))
            self.assertEqual(out['fixed_points'],len(ref))
            for name,h in out['sha256'].items():
                self.assertEqual(digest(root/name),h)
            with (root/'merged.ply').open('rb') as f:
                self.assertEqual(f.read(len(header(0))),header(len(ids)+len(ref)))
                self.assertEqual(f.read(ref.nbytes),ref.tobytes())
                self.assertEqual(len(f.read()),12*len(ids))

    def test_invalid_chain(self):
        for T in (np.zeros((4,4)),np.diag([-1.,1,1,1]),np.full((4,4),np.nan)):
            with self.assertRaises(ValueError):
                check_prior(T,.01,.003)


if __name__=='__main__':
    unittest.main()
