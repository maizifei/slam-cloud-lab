import unittest
from schedule import *
class Test(unittest.TestCase):
    def test_stale(self):
        x=Schedule('adaptive',0);s=10**9
        self.assertTrue(x.choose(s,None)[0])
        self.assertFalse(x.choose(4*s,None)[0])
        self.assertTrue(x.choose(6*s,None)[0])
        self.assertFalse(x.choose(7*s,None)[0])
        self.assertTrue(x.choose(8*s,7*s)[0])
        self.assertFalse(x.choose(11*s,7*s)[0])
        self.assertTrue(x.choose(13*s,7*s)[0])
    def test_blackout(self):
        x=Schedule('blackout',100);s=10**9
        for offset,want in [(19,True),(20,False),(49,False),(50,True)]:
            self.assertEqual(x.choose(100+offset*s,None)[0],want)
    def test_full_rate(self):
        x=Schedule('full-rate',0)
        for t in (1,4_000_000_000,16_000_000_000):self.assertTrue(x.choose(t,None)[0])
    def test_future_ack(self):
        with self.assertRaises(AssertionError):Schedule('adaptive',0).choose(1,2)
if __name__=='__main__':unittest.main()

