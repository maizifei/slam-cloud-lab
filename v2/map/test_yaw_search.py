import unittest
import numpy as np
from scipy.spatial import cKDTree
from yaw_search import distinct,wrap,solve,rz
class FullCircleTest(unittest.TestCase):
    def test_circular_distance(self):
        cfg={'min_distinct_translation_m':1.,'min_distinct_yaw_deg':10.}
        self.assertEqual(wrap(180),-180)
        self.assertFalse(distinct((0,0,0,179),(0,0,0,-179),cfg))
        self.assertTrue(distinct((0,0,0,179),(0,0,0,-165),cfg))
    def test_full_circle_synthetic(self):
        rng=np.random.default_rng(123)
        src=rng.normal(size=(300,3))*[7,2,1]+[4,2,0]
        dst=rz(60).apply(src)
        r=dict(coarse_grid=dict(xy_m=[0],z_m=[0],yaw_deg=list(range(-180,180,15))),fine_grid=dict(xy_m=[0],z_m=[0],yaw_deg=[0]),refine_basins=3,min_distinct_translation_m=1.,min_distinct_yaw_deg=10.,min_startup_support=.6,min_distinct_margin=.03)
        q=solve(cKDTree(dst),src,[0]*6,0,r)
        self.assertEqual(q['best']['offset'],[0,0,0,60])
        self.assertTrue(q['startup_screen_pass'])
if __name__=='__main__':unittest.main()
