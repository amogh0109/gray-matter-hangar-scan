import unittest
import numpy as np
from analysis.r10_overlap_calibration import constraints,robust
from analysis.r10_station_calibration import equations


class CalibrationTests(unittest.TestCase):
    def test_leave_head_out_detects_real_disagreement(self):
        grid=np.array(np.meshgrid(np.linspace(-.01,.01,11),np.linspace(-.01,.01,11))).reshape(2,-1).T
        cloud=np.vstack([np.c_[grid,np.full(len(grid),offset)] for offset in (0.,0.,.001)])
        head=np.repeat([1,2,3],len(grid))
        out={r[0]:r for r in constraints(np.zeros(3),cloud,head,0)}
        self.assertIn(3,out)
        _,point,normal,plane,_=out[3]
        self.assertAlmostEqual(abs(point@normal-plane),.001,places=8)
        self.assertEqual(constraints(np.zeros(3),cloud,head,1),[])

    def test_ambiguous_surface_is_not_calibration_reference(self):
        grid=np.array(np.meshgrid(np.linspace(-.01,.01,11),np.linspace(-.01,.01,11))).reshape(2,-1).T
        cloud=np.vstack([np.c_[grid,np.full(len(grid),offset)] for offset in (-.005,0.,.005)])
        head=np.repeat([1,2,3],len(grid))
        self.assertEqual(constraints(np.zeros(3),cloud,head,0),[])

    def test_multi_axis_fit_retains_physical_units(self):
        rng=np.random.default_rng(42)
        points=rng.uniform(-40,40,(500,3))
        normals=np.eye(3)[rng.integers(0,3,len(points))]
        A=equations(points,normals,np.array([1.,2.,3.]))
        x=np.array([.0001,-.0002,.0003,.0001,.0002,.0003,-.0004,.00005])
        estimated,condition=robust(A,-A@x,np.full(len(points),.001))
        np.testing.assert_allclose(estimated,x,atol=1e-10)
        self.assertLess(condition,100)


if __name__=='__main__':
    unittest.main()
