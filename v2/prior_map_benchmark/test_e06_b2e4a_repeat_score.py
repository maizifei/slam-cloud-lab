import unittest
from e06_b2e4a_repeat_score import stats, qualification

def rec(matched=432,correct=390,danger=2,driver_returncode=0,native_complete=True):
    return dict(metrics=dict(matched=matched,correct=correct,danger=danger,missing=432-matched),driver_returncode=driver_returncode,native_complete=native_complete)
class ResourceSummaryTest(unittest.TestCase):
    def test_range(self):
        self.assertEqual(stats([1,2,3]),dict(min=1,median=2,max=3,relative_range=1))
        self.assertIsNone(stats([0,0,0])['relative_range'])
    def test_good_repeat(self):
        self.assertTrue(qualification([rec(),rec(correct=391),rec(correct=388)])['screen_pass'])
    def test_failure_not_hidden(self):
        self.assertFalse(qualification([rec(),rec(matched=400,correct=100,danger=20),rec(driver_returncode=1,native_complete=False)])['screen_pass'])
    def test_bad_resource(self):
        with self.assertRaises(AssertionError):stats([1,float('nan'),2])
if __name__=='__main__':unittest.main()
