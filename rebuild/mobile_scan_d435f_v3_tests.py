"""Small checks for the isolated future D435f model. No release edits."""
import os
from unittest.mock import patch
import unittest

import numpy as np

from .mobile_scan_sensor import profile,Exposure,pixels
from .mobile_scan_d435f_v3 import VarianceExposure,settings,VERSION,SAFETY,WHITE,resolve
from .mobile_scan_d435f_bench import bench_model,measure


class Candidate(unittest.TestCase):
    def test_contract(self):
        original={'mobile_profile':SAFETY}
        opt=dict(original,depth_noise_profile=VERSION)
        with patch.dict(os.environ,GRAYMATTER_D435F_NOISE=VERSION):
            self.assertEqual(resolve(original),(profile('D435f'),Exposure))
            self.assertEqual(resolve({},replay=True),(profile('D435'),Exposure))
            self.assertEqual(resolve(opt),(settings(),VarianceExposure))
        for bad in ({'depth_noise_profile':VERSION},dict(opt,mobile_profile='rbkairos-reference-d435'),
                    dict(original,depth_noise_profile=WHITE),dict(original,depth_noise_profile=None)):
            with self.assertRaises(ValueError):
                resolve(bad)
        self.assertEqual(settings()['dropout'],profile('D435f')['dropout'])
        self.assertNotIn('noise_model',profile('D435f'))

    def test_noise_tamper(self):
        m,d=bench_model(1.,0.)
        with self.assertRaises(ValueError):
            VarianceExposure(m,d,sensor=dict(settings(),dropout=0.))

    def test_full_frame_repeat(self):
        m,d=bench_model(1.,-25.)
        a=VarianceExposure(m,d)
        b=VarianceExposure(m,d)
        first=a.read(pixels(1))
        self.assertEqual(first.dtype,np.uint16)
        self.assertEqual(first.shape,(720,1280))
        np.testing.assert_array_equal(first,b.read(pixels(1)))
        second=a.read(pixels(1))
        self.assertFalse(np.array_equal(first,second))
        np.testing.assert_array_equal(second,b.read(pixels(1)))
        self.assertTrue(((first==0)|((first>=300)&(first<=3000))).all())
        self.assertFalse(np.array_equal(a.pixel_scale,
                                        VarianceExposure(m,d,seed=98861).pixel_scale))

    def test_calibration_proxy(self):
        x=measure(WHITE,1.,0.,1138,n=4)
        vals=x['metrics']
        self.assertLess(vals['temporal_pct'],1.)
        self.assertGreater(vals['temporal_pct'],.3)
        self.assertTrue(1.65<vals['spatial_pct']<=2.)
        self.assertLess(abs(vals['bias_pct']),2.)
        self.assertAlmostEqual(vals['fill_pct'],99.,delta=.05)
