import unittest
from startup_diag import receipt,obs_metrics,resolve,read,REQ,ARMS
from patch_startup_diag import once
class D1Tests(unittest.TestCase):
    def test_request(self):self.assertEqual(resolve(read(REQ))['arms'],list(ARMS))
    def test_exact_ns(self):
        n=1764590367894611597
        self.assertTrue(receipt([n,n+1],[n,n+1],0)['exact_ordered_match'])
        self.assertFalse(receipt([n,n+1],[n+1,n],0)['exact_ordered_match'])
        self.assertEqual(receipt([n,n+1],[n],0)['missing'],1)
    def test_obs(self):
        s='MAP_DIAG_OBS stamp=1.0 iter=0 pts=20 candidates=20 used=10 info_trace=1 rhs_norm=0 norm=1\nMAP_DIAG_OBS stamp=1.0 iter=1 pts=20 candidates=15 used=3 info_trace=1 rhs_norm=0 norm=2\nMAP_DIAG_OBS stamp=2.0 iter=0 pts=20 candidates=20 used=0 info_trace=0 rhs_norm=0 norm=101'
        o=obs_metrics(s);self.assertEqual(o['frames'],2);self.assertEqual(o['zero_constraint_frames'],1);self.assertEqual(o['first_events']['p_norm_gt_100']['relative_s'],1)
    def test_strict_source_patch(self):
        self.assertEqual(once('abc','b','x'),'axc')
        with self.assertRaises(ValueError):once('bbb','b','x')
if __name__=='__main__':unittest.main()
