import math
import unittest

import numpy as np

from analysis.r10_s04_audit import Recovery
from rebuild.r10_dense_detail_plan import possible_centers,select_windows,COLS,ROWS,PITCH
from rebuild.r09_density_probe import intervals


class TrialTests(unittest.TestCase):
    def test_exact_threshold_recovery(self):
        surface=np.array([[0.,0.,0.],[1.,0.,0.],[2.,0.,0.],[3.,0.,0.]])
        unknown=np.array([[True,True,False,True],[True,True,True,True]])
        rec=Recovery(surface,unknown)
        rec.update(np.array([[0.,0.,.002],[1.,0.,.010],[2.,0.,.09],[3.,0.,.101]]))
        np.testing.assert_array_equal(rec.remaining,[[False,True,False,True],[False,False,False,True]])

    def test_angular_prefilter_conservative_against_native_bounds(self):
        a=np.arange(COLS)*PITCH;e=math.radians(-55)+(np.arange(ROWS)+.5)*PITCH
        rng=np.random.default_rng(17)
        for window in ([10,905,20,915],[30000,31790,15000,16790],[79000,79895,31000,31895]):
            c0,c1,r0,r1=window
            az=rng.uniform((c0-80)*PITCH,(c1+80)*PITCH,200)
            el=rng.uniform(math.radians(-55)+(r0-80)*PITCH,math.radians(-55)+(r1+80)*PITCH,200)
            points=np.column_stack((np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)))*rng.uniform(1,60,(200,1))
            kept=possible_centers(points,np.zeros(3),np.eye(3),window)
            for i,p in enumerate(points):
                rays=intervals(p,np.zeros(3),np.eye(3),a,e,.027)
                if rays is None or not len(rays):
                    continue
                cols=rays[:,0]//ROWS
                hit=((cols>=c0)&(cols<c1)&(rays[:,0]<cols*ROWS+r1)&(rays[:,1]>cols*ROWS+r0)).any()
                self.assertFalse(hit and not kept[i])

    def test_per_ray_ranking_prefers_fresh_smaller_aperture(self):
        rows=[]
        for width,repeat,row,x in [(1790,False,1,0),(895,False,1,450),(895,True,2,10000)]:
            rows.append(dict(sid=1,row=row,window=[x,x+width,0,width],window_cells=width**2,
                urgency=1.,quality=1.,reobserve=repeat))
        chosen,_=select_windows(rows,2)
        self.assertEqual([r['row'] for r in chosen],[1,2])
        self.assertEqual(chosen[0]['window_cells'],895**2)


if __name__=='__main__':
    unittest.main()
