"""Bounded CPU checks for opt-in HD stereo. No scoring or flight geometry."""
import json
import os
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np
from scipy.stats import binom

from .mobile_scan_sensor import Exposure,from_report,pixels,FX,BASELINE
from .mobile_scan_envelope import VERSION,LOSS
from .mobile_rig import BASE,CAMERA,RADIUS

SCAN=dict(mobile_profile='rbkairos-safety-d435f',depth_noise_profile=VERSION)
OLD=dict(mobile_profile='rbkairos-safety-d435f')


def target(distance,*,shadow=False,size=1.):
    x,y,z=CAMERA
    block=f'<geom type="box" size=".001 .002 .2" pos="{x+.5} {y-.0145} {z}"/>' if shadow else ''
    model=mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
        <body name="{BASE}" pos="0 0 {RADIUS}"/>
        <geom type="box" size=".01 {size} {size}" pos="{x+distance+.01} {y} {z}"/>
        {block}</worldbody></mujoco>""")
    data=mj.MjData(model)
    mj.mj_forward(model,data)
    return model,data


def exact_camera(z,*,shadow=False):
    model,data=target(z,shadow=shadow)
    cam=Exposure(model,data,sensor=from_report(SCAN))
    # Isolate the nominal optical aperture on a known test stand only.
    cam.mount_error[:]=0.
    cam.pitch_error=cam.yaw_error=0.
    return cam


class Envelope(unittest.TestCase):
    def setUp(self):
        self.enterContext(patch.dict(os.environ,GMR_D435_CPU='1'))

    def test_selection(self):
        self.assertEqual(from_report(SCAN),from_report(SCAN,replay=True))
        self.assertEqual(from_report(SCAN)['noise_model'],VERSION)
        self.assertNotIn('noise_model',from_report(OLD))
        for bad in (dict(SCAN,depth_noise_profile=None),dict(SCAN,depth_noise_profile='unknown'),
                    dict(SCAN,mobile_profile='rbkairos-reference-d435'),dict(depth_noise_profile=VERSION)):
            with self.assertRaises(ValueError):
                from_report(bad)
        cam=exact_camera(1.)
        with self.assertRaises(ValueError):
            cam.read(pixels(2))
        with self.assertRaises(ValueError):
            Exposure(cam.model,cam.data,sensor=dict(cam.sensor,dropout=.001))
        self.assertEqual(json.loads(json.dumps(cam.sensor)),cam.sensor)

    def test_budget(self):
        n=1024*576
        self.assertLessEqual(binom.sf(n//100,n,LOSS),1e-6)
        self.assertGreater(binom.sf(n//100,n,LOSS+1e-6),1e-6)

    def test_minimum_aperture(self):
        self.assertFalse(exact_camera(.279).full().any())
        cam=exact_camera(.281)
        image=cam.full()
        width=round(FX*BASELINE/.281)
        self.assertFalse(image[:,:width].any())
        self.assertEqual(cam.losses['stereo'],width*720)
        self.assertGreater(np.count_nonzero(image[:,width]),600)
        # Preserve measurement scatter at the optical boundary.
        self.assertTrue(np.any((image>0)&(image<280)))
        self.assertTrue(np.any(image>281))
        self.assertFalse(exact_camera(3.01).full().any())

    def test_projector(self):
        a=exact_camera(1.)
        b=exact_camera(1.,shadow=True)
        center=np.s_[250:450,639:641]
        self.assertGreater(np.count_nonzero(a.full()[center]),350)
        image=b.full()
        self.assertFalse(image[center].any())
        self.assertGreater(b.losses['projector'],0)
        self.assertEqual(sum(b.losses.values())+np.count_nonzero(image),image.size)

    def test_legacy_and_replay(self):
        model,data=target(2.,size=7.)
        # Exact archived 2 m bench geometry and seed, without noise reconfiguration.
        original=Exposure(model,data,30491,sensor=from_report(OLD,replay=True))
        self.assertIsNone(original.indoor)
        self.assertEqual(original.sensor['dropout'],.03)
        a=Exposure(model,data,sensor=from_report(SCAN))
        b=Exposure(model,data,sensor=from_report(SCAN,replay=True))
        first=a.full()
        np.testing.assert_array_equal(first,b.full())
        second=a.full()
        self.assertFalse(np.array_equal(first,second))
        np.testing.assert_array_equal(second,b.full())
