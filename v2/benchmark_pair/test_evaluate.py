import unittest,numpy as np
from evaluate import stats,pair,interp,rpe,validate_time
class BenchmarkTest(unittest.TestCase):
    def test_error_and_sign(self):
        g=np.zeros((2,3));l=np.array([[3,4,0],[0,0,2]]);h=l/2
        self.assertAlmostEqual(pair(l,h,g)['hf_reduction_3d_pct'],50)
        self.assertAlmostEqual(stats(l)['rmse_3d_m'],np.sqrt(29/2))
        self.assertIsNone(pair(g,h,g)['hf_reduction_3d_pct'])
        self.assertLess(pair(h,l,g)['hf_reduction_3d_pct'],0)
    def test_interpolate_and_reject(self):
        t=np.array([0,100_000_000]);p=np.array([[0,0,0,0,0,0,1],[1,2,3,0,0,0,1]],float)
        self.assertTrue(np.allclose(interp(t,p,50_000_000,60_000_000)[0][:3],[.5,1,1.5]))
        with self.assertRaises(ValueError):interp(t,p,50_000_000,40_000_000)
        with self.assertRaises(ValueError):interp(t,p,-1,60_000_000)
        with self.assertRaises(ValueError):validate_time(np.array([0,0]))
    def test_displacement_ignores_translation_offset(self):
        t=np.arange(25)*100_000_000;g=np.column_stack((np.arange(25),np.zeros((25,2))))
        q=rpe(t,g+5,2*g,g,1,.01)
        self.assertEqual(q['lio']['rmse_3d_m'],0)
        self.assertEqual(q['hf']['rmse_3d_m'],10)
        self.assertIsNone(rpe(t,g,g,g,10,.01))
if __name__=='__main__':unittest.main()
