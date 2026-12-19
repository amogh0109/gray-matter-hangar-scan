import unittest
from unittest.mock import patch
import numpy as np

from rebuild.r12_registration import (corrected_base,map_update,planar_delta,
                                      register_with_external_anchor,relocalize)
from rebuild.r09_registration import planar_matrix
from rebuild.r12_sensor import register_depth


class RegistrationTests(unittest.TestCase):
    def test_absolute_map_update_preserves_lever_arm(self):
        raw=np.array([1.,2.,.2]);corrected=np.array([1.4,1.7,.3])
        camera=np.eye(4);camera[:3,3]=[1.6,2.2,.9]
        final=planar_matrix(corrected)@np.linalg.inv(planar_matrix(raw))@camera
        np.testing.assert_allclose(corrected_base(raw,camera,final),corrected,atol=1e-12)
        gate={'accepted':True,'posterior_covariance':(np.eye(6)*.0001).tolist()}
        pose,cov=map_update(raw,camera,final,gate)
        np.testing.assert_allclose(pose,corrected,atol=1e-12)
        self.assertTrue((np.linalg.eigvalsh(cov)>0).all())
        self.assertNotEqual(cov[0,2],0.)
        with self.assertRaises(ValueError):map_update(raw,camera,final,{'accepted':False})

    def test_independent_anchor_rejection_returns_raw_pose(self):
        raw=np.eye(4);raw[2,3]=1.
        source=np.tile([0.,0.,1.],(300,1))
        with patch('rebuild.r12_registration.align',return_value=(raw,{'accepted':False,'reason':'holdout failed'})):
            T,gate=register_with_external_anchor(source,None,raw,np.zeros(3),np.array([.5,0.,0.]),
                       np.eye(3)*.001,np.eye(6)*.0001,np.empty((0,3)),.01)
        self.assertFalse(gate['accepted']);np.testing.assert_array_equal(T,raw)
        self.assertNotIn('updated_base_estimate',gate)

    def test_no_depth_cannot_relocalize(self):
        T=np.eye(4)
        final,gate=relocalize(np.empty((0,3)),None,T,T,np.eye(6),np.empty((0,3)),.01)
        self.assertFalse(gate['accepted']);np.testing.assert_array_equal(final,T)

    def test_missing_raw_covariance_refused_before_depth_processing(self):
        with self.assertRaises(ValueError):
            register_depth(None,None,np.empty((0,3)),.01,np.eye(4),np.zeros(3),np.zeros((3,3)),mode='track')


if __name__=='__main__':
    unittest.main()
