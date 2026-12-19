"""Small independent threshold and streaming tests. No simulator or output writes."""
import unittest
from pathlib import Path
import numpy as np
import igl
from scipy.spatial import cKDTree
if __package__:
    from . import stream_replicates as sr
else:
    import stream_replicates as sr


class Confirmation(unittest.TestCase):
    def test_inclusive(self):
        # Distance boundary unit test, no acquisition or user output.
        for d,expected in ((0,2),(.003,2),(np.nextafter(.003,np.inf),1),
                           (.1,1),(np.nextafter(.1,np.inf),0)):
            tracker=sr.Hits(np.zeros((1,3)))
            tracker.add(np.array([[d,0,0]]))
            self.assertEqual(tracker.flags.item(),expected)

    def test_cutoff_equivalence(self):
        path=Path(__file__).resolve().parents[1]/'public/models/b787_10.stl'
        v,f=igl.read_triangle_mesh(str(path))
        surface,_=sr.samples(v,f,8675309,count=10000)
        # Test the exact exclusion predicate with mathematical query values.
        # Neither the surface samples nor query values leave this test.
        probes=surface+np.random.default_rng(118).uniform(-.23,.23,surface.shape)
        tree=igl.AABB()
        tree.init(v,f)
        distances=tree.squared_distance(v,f,probes)[0]
        keep=distances<=.1**2
        self.assertTrue(keep.any() and not keep.all())
        ref=cKDTree(probes[keep]).query(surface)[0]
        flags=(ref<=.003).astype(int)+(ref<=.100).astype(int)
        tracker=sr.Hits(surface)
        for block in np.array_split(probes,7):
            tracker.add(block)
            tracker.refresh()
        np.testing.assert_array_equal(tracker.flags,flags)

    def test_ordered_rng(self):
        path=Path(__file__).resolve().parents[1]/'public/models/b787_10.stl'
        v,f=igl.read_triangle_mesh(str(path))
        a,area=sr.samples(v,f,20261217,count=101005)
        b,control=sr.samples(v,f,42,count=101005)
        self.assertAlmostEqual(area,control,places=8)
        self.assertFalse(np.array_equal(a,b))
        np.testing.assert_array_equal(a,sr.samples(v,f,20261217,count=len(a))[0])
