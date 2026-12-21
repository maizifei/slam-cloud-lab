import unittest
from full_r5 import resolve,read,REQ,qualify
from full import full_stats
from a1 import compare
class R5Tests(unittest.TestCase):
    def test_request(self):
        p=resolve(read(REQ));self.assertIsNone(p['duration_s'])
        for changes in ({'rate':2},{'duration_s':90},{'promotion':True}):
            with self.assertRaises(ValueError):resolve(dict(read(REQ),**changes))
    def test_gate(self):
        c=[[100+i*.1,i*.001,0,0,0,0,0,1] for i in range(5843)]
        p=c[:852];x=compare(c,c);d=compare(p,p)
        r=dict(runtime_exit=0,stats=full_stats(c),vs_historical_c=x,historical_c_vs_run=x,delivery_pass=True,qos_pass=True,startup_telemetry_equal=True,prefix_vs_d1=d,d1_vs_prefix=d,observations=dict(frames=5843,nonfinite_records=0,zero_constraint_frames=0))
        self.assertTrue(qualify(r,c,len(p)))
        for k in ('delivery_pass','qos_pass','startup_telemetry_equal'):
            self.assertFalse(qualify(dict(r,**{k:False}),c,len(p)))
        self.assertFalse(qualify(dict(r,observations=dict(r['observations'],zero_constraint_frames=1)),c,len(p)))
        self.assertFalse(qualify(dict(r,stats=full_stats(p)),c,len(p)))
