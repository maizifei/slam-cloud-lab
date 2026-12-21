import unittest,copy
from full import resolve,read,REQUEST,full_gate,full_stats
from a1 import compare
class FullTests(unittest.TestCase):
    def test_request(self):
        r=read(REQUEST);resolve(r)
        for changes in ({'rate':2},{'duration_s':90},{'historical_samples':852}):
            with self.assertRaises(ValueError):resolve(dict(r,**changes))
    def test_full_gate(self):
        c=[[100+i*.1,i*.001,0,0,0,0,0,1] for i in range(5843)]
        def rec(a):return dict(runtime_exit=0,stats=full_stats(a),vs_historical_c=compare(a,c),historical_c_vs_run=compare(c,a))
        self.assertTrue(full_gate(rec(c),c))
        self.assertFalse(full_gate(rec(c[:852]),c))
        self.assertFalse(full_gate(rec([[r[0],r[1]+1,0,0,0,0,0,1] for r in c]),c))
        self.assertFalse(full_gate(dict(rec(c),runtime_exit=1),c))
if __name__=='__main__':unittest.main()
