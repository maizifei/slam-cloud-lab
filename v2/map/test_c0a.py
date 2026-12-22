import copy,json,math,unittest
from pathlib import Path
from map_bridge_gate import Gate,covariance
from c0a_prepare import REQ
R=json.loads(REQ.read_text())
N=1764590375000000001
def rec(n=N):
    return dict(schema_version='map-observation-v0.1-offline',parent_frame='prior_map',child_frame='imu',clock_domain=R['clock_domain'],map_id=R['map_id'],map_sha256=R['map_sha256'],source_cloud_sha256='a'*64,stamp_ns=str(n),observation_valid=True,reason='accepted',covariance_status='unqualified',fusion_eligible=False,measurement=dict(position_m=[1.,2.,3.],orientation_xyzw=[0.,0.,0.,1.],covariance_6x6=None))
def gate(enabled=True,approved=True):
    g=Gate(R,enable_diagnostic=enabled)
    if approved:g.approve(dict(approved=True,approved_seed_sha256=R['startup_seed_sha256'],promotion=False),N-2,N-3)
    return g
def call(g,r,now=N+1,state=N):return g.process(r,now,state)
class Test(unittest.TestCase):
    def test_default_off(self):self.assertEqual(call(gate(False),rec())['reason'],'diagnostic_disabled')
    def test_approval(self):
        g=gate(approved=False);self.assertEqual(call(g,rec())['reason'],'startup_withheld')
        with self.assertRaises(ValueError):g.approve(dict(approved=False,approved_seed_sha256=R['startup_seed_sha256'],promotion=False),N,N)
        with self.assertRaises(ValueError):g.approve(dict(approved=True,approved_seed_sha256=R['startup_seed_sha256'],promotion=False),N-1,N)
    def test_pose(self):
        g=gate();v=call(g,rec());self.assertEqual(v['reason'],'diagnostic_pose');self.assertFalse(v['hf_eligible']);self.assertEqual(v['pose']['position_m'],[1.,2.,3.]);self.assertEqual(call(g,rec())['reason'],'duplicate_or_reordered')
    def test_reject_no_pose(self):
        r=rec();r.update(observation_valid=False,reason='low_overlap',measurement=None);v=call(gate(),r);self.assertEqual(v['reason'],'matcher_rejected');self.assertIsNone(v['pose'])
        r['measurement']=rec()['measurement'];self.assertEqual(call(gate(),r)['reason'],'rejected_pose')
    def test_wrong_context(self):
        for k,v in [('parent_frame','enu'),('child_frame','lidar'),('clock_domain','wall'),('map_sha256','b'*64),('map_id','wrong'),('fusion_eligible',True),('stamp_ns',float(N))]:
            r=rec();r[k]=v;v=call(gate(),r);self.assertIsNone(v['pose'])
        self.assertEqual(call(gate(),rec(),N-1)['reason'],'stale_or_future')
        self.assertEqual(call(gate(),rec(),N+250000001)['reason'],'stale_or_future')
        self.assertEqual(call(gate(),rec(),N+1,N-1)['reason'],'state_stamp_mismatch')
    def test_covariance(self):
        c=covariance(R['policy']);self.assertEqual([c[x] for x in (0,7,14)],[.25]*3);self.assertAlmostEqual(c[21],math.radians(10)**2)
        for i in range(36):
            if i%7:self.assertEqual(c[i],0)
        for bad in [0,-1,float('nan'),float('inf'),.1]:
            p=copy.deepcopy(R['policy']);p['position_sigma_m'][0]=bad
            with self.assertRaises(ValueError):covariance(p)
    def test_no_fake_input_covariance(self):
        r=rec();r['measurement']['covariance_6x6']=[0]*36;self.assertIsNone(call(gate(),r)['pose'])
if __name__=='__main__':unittest.main()
