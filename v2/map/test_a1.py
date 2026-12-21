import copy,unittest
from a1 import resolve,read,REQUEST,RETRY_REQUEST,compare,stats,short_gate
class ProbeTests(unittest.TestCase):
 def test_plan(self):
    r=read(REQUEST);p=resolve(r)
    retry=read(RETRY_REQUEST);self.assertEqual(dict(r,experiment_id='V2-P1-07-A1-R'),retry);resolve(retry)
    self.assertFalse(p['hf_launched']);self.assertFalse(p['gnss_replayed'])
    for q in [dict(r,rate=2),dict(r,map_sequence='construction_seq2'),dict(r,duration_s=600)]:
      with self.assertRaises(ValueError):resolve(q)
 def test_trajectory(self):
    a=[[100+i*.1,i*.1,0,0,0,0,0,1] for i in range(800)]
    b=[[r[0],r[1]+.1,0,0,0,0,0,1] for r in a]
    c=compare(a,b);self.assertEqual(c['pairs'],800);self.assertAlmostEqual(c['rmse_m'],.1)
    self.assertTrue(short_gate(dict(runtime_exit=0,stats=stats(a),vs_historical_c=c),800))
    self.assertFalse(short_gate(dict(runtime_exit=1,stats=stats(a),vs_historical_c=c),800))
    self.assertFalse(short_gate(dict(runtime_exit=0,stats=stats(a),vs_historical_c=compare(a[:10],b)),800))
    self.assertFalse(short_gate(dict(runtime_exit=0,stats=stats(a),vs_historical_c=compare(a,[[r[0],r[1]+1,0,0,0,0,0,1] for r in a])),800))
if __name__=='__main__':unittest.main()
