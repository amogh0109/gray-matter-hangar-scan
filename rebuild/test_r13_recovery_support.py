import unittest
import numpy as np
from scipy.spatial import cKDTree

from rebuild.r13_recovery_support import rank,measured_depth_map
from rebuild.r13_registration import covariance_seeds


class MeasuredMap:
    def __init__(self,p):self.p=p
    def patch(self,world,radius):return self.p


class RecoveryTests(unittest.TestCase):
    def test_nearer_measured_return_vetoes_keyframe(self):
        grid=np.array(np.meshgrid(np.linspace(-.2,.2,30),np.linspace(-.15,.15,30))).reshape(2,-1).T
        front=np.c_[grid,np.ones(len(grid))]
        hidden=front*1.3
        normals=np.tile([0.,0.,1.],(len(hidden),1))
        key=(cKDTree(hidden),normals,hidden)
        q=rank(np.eye(4),[key],np.zeros(2),MeasuredMap(front))
        self.assertFalse(q['eligible']);self.assertIsNone(q['best'])
        self.assertTrue(measured_depth_map(np.eye(4),MeasuredMap(front)))

    def test_covariance_seed_uses_bounded_correlated_axes(self):
        C=np.eye(6)*.0001;C[0,0]=C[5,5]=.01;C[0,5]=C[5,0]=.009
        seeds=covariance_seeds(np.eye(4),np.eye(4),C,1.)
        self.assertGreater(len(seeds),2)
        for T in seeds:
            self.assertLessEqual(np.linalg.norm(T[:2,3]),1.5)
            self.assertLessEqual(abs(np.arctan2(T[1,0],T[0,0])),.25)


if __name__=='__main__':unittest.main()
