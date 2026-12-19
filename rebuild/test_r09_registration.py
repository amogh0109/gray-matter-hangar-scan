"""CPU checks of propagated covariance, failure gates and measured replay."""
import json
import os
from pathlib import Path
import unittest
import numpy as np
from . import r09_registration as reg
from .r08_registration import Reference
from .r08_pixels import measured
from .r09_sensor import register_depth
from .r08_sensor import recover
from . import r09_store
from tempfile import TemporaryDirectory


class Motion(unittest.TestCase):
    def test_wheel_covariance(self):
        prior=reg.OdometryPrior([0,0,0])
        first=prior.camera_covariance([0,0,0],np.eye(4))
        for _ in range(100):
            prior.update([.1,0,0])
        pose=prior.pose
        T=reg.planar_matrix(pose)
        C=prior.camera_covariance(pose,T)
        self.assertGreater(C[5,5],first[5,5])
        self.assertGreater(C[1,1],C[0,0])
        self.assertGreater(abs(C[1,5]),.001)
        self.assertTrue(np.all(np.linalg.eigvalsh(C)>0))

    def test_flat_target(self):
        grid=np.mgrid[-.35:.35:.005,-.28:.28:.005].reshape(2,-1).T
        plane=np.column_stack((grid,np.full(len(grid),1.30)))
        class Surface:
            def patch(self,*_):
                return plane
        _,gate=reg.align(plane,Surface(),np.eye(4),np.diag(np.square([.04]*3+[.02]*3)))
        self.assertFalse(gate['accepted'])
        self.assertEqual(gate['reason'],'poorly constrained residual pose')

    def test_temporal_disagreement(self):
        grid=np.mgrid[-.42:.42:.004,-.32:.32:.004].reshape(2,-1).T
        source=np.column_stack((grid,np.full(len(grid),1.3)))
        previous=reg.measured_patch(source,np.eye(4))
        T=np.eye(4)
        T[2,3]=.023
        check=reg.sequence_check(source,T,previous)
        self.assertEqual(check['status'],'disagreement')


@unittest.skipUnless(os.environ.get('R09_REPLAY_INDEX'),'need measured archived reference')
class Archived(unittest.TestCase):
    def test_measured_first_three(self):
        out=Path(os.environ['R09_REPLAY_OUT'])
        reference=Reference.__new__(Reference)
        reference.index=np.load(os.environ['R09_REPLAY_INDEX'],allow_pickle=False,mmap_mode='r')
        raw=json.loads((out/'run.json').read_bytes())
        motion=json.loads((out/'motion.json').read_bytes())
        estimates=motion['estimates']
        registrar=reg.TrajectoryRegistrar(estimates[0]['pose'])
        i=0
        for j in range(3):
            frame=json.loads((out/'mr130'/f'{j:05d}.json').read_bytes())
            while i+1<len(estimates) and estimates[i+1]['t']<=frame['t']+1e-6:
                a,b=np.asarray(estimates[i]['pose']),np.asarray(estimates[i+1]['pose'])
                delta=reg.rotation2(a[2]).T@(b[:2]-a[:2])
                da=np.arctan2(np.sin(b[2]-a[2]),np.cos(b[2]-a[2]))
                registrar.update([*delta,da])
                i+=1
            z,_=measured(out,j,frame)
            result,gate,ids,xyz,stable=register_depth(z,reference,np.array([s['xyz'] for s in raw['stations']]),
                raw['acquisition']['fixture_margin_m'],np.array(frame['prior']),np.array(estimates[i]['pose']),registrar)
            self.assertTrue(gate['accepted'])
            self.assertEqual(len(ids),stable)
            self.assertLess(gate['held_after_mm'],1.5)
            for k in range(0,len(ids),150000):
                sl=slice(k,k+150000)
                np.testing.assert_array_equal(xyz[sl],recover(ids[sl],z,result))
            if j==1:
                with TemporaryDirectory() as tmp:
                    f=Path(tmp)/'pixels.npy'
                    sha=r09_store.write_array(f,ids)
                    np.testing.assert_array_equal(ids,r09_store.read_array(f,sha))
            print('measured frame',j,len(ids),gate['held_after_mm'])


if __name__=='__main__':
    unittest.main()
