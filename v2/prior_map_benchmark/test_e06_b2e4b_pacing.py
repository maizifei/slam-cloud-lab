import unittest
from e06_b2e4b_pacing import target_ns,deadline_counts
class TestPacing(unittest.TestCase):
 def test_integer_rate(self):
  self.assertEqual([target_ns(100,7,18,p) for p in ('HALF','ONE','DOUBLE')],[122,111,105])
 def test_missing_in_denominator(self):
  d=deadline_counts([('correct',100),('correct',101),('danger',99),('missing',None)],(100,))
  self.assertEqual(d['100'],dict(expected=4,matched=2,correct=1,danger=1,not_timely_correct=3))
if __name__=='__main__':unittest.main()
