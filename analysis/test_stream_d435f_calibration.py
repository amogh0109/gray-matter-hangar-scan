"""Analytical metric checks only. No scan evidence generated."""
import unittest

import numpy as np
from . import stream_d435f_calibration as c


class Calibration(unittest.TestCase):
    def test_sdk_coordinates(self):
        self.assertEqual(c.bounds(1280),[127,1152])
        self.assertEqual(c.bounds(720),[71,648])

    def test_temporal_ratio_and_raw_fill(self):
        data=np.tile(np.array([990,1010],dtype='<u2'),20).reshape(40,1,1)
        roi=np.repeat(data,100,axis=2)
        roi[:,:,0]=0
        r=c.raw_stats(roi)
        self.assertEqual(r['fill_pct'],99.)
        self.assertEqual(r['never_observed'],1)
        self.assertEqual(r['below_99'],0)
        self.assertAlmostEqual(r['temporal_readme_pct'],1.)
        roi[5,0,1]=0
        self.assertEqual(c.raw_stats(roi)['below_99'],1)
        with self.assertRaises(ValueError):
            c.raw_stats(roi[1:])

    def test_guard(self):
        meta=dict(c.EXPECTED,session_id='one',unit_id='unit',preset='default',firmware='rev',
                  lighting_id='lab',sha256='a'*64,fps=30,z_m=.28,ambient_c=22,case_c=31,
                  projector_c=35,fx=675,fy=650,cx=639.5,cy=359.5,distance_uncertainty_m=.0001)
        other=dict(meta,session_id='two',sha256='b'*64)
        c.match(meta,other)
        for change in (dict(projector_c=60),dict(ambient_c=36),dict(case_c=51),dict(fps=90),
                       dict(sha256='a'*64),dict(camera='D435'),dict(provenance='simulation'),
                       dict(session_id='one'),dict(z_m=.279),dict(ambient_c=-1),
                       dict(post_processing=True),dict(emitter_mw=100),dict(preset='high')):
            with self.assertRaises(ValueError):
                c.match(meta,dict(other,**change))
