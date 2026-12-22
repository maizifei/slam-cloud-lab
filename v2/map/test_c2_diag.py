import copy,json,unittest
from pathlib import Path
from c2_diag import ambiguous_fixture,SEARCH,REQ
from startup_guard import decision
from map_observation_contract import record,validate,canonical_stamp
from native import read
class C2Contracts(unittest.TestCase):
    def setUp(self):
        self.r=read(SEARCH);self.spec=read(REQ)['observation_contract']
        self.manifest=dict(map_frame='prior_map',pose_child_frame='imu',map_id='fixture',map_sha256='a'*64)
        self.row=dict(stamp_ns='1764590368709595203',accepted='1',observation_valid='1',candidate_valid='1',pre_geometry_accept='1',reason='accepted',x='1',y='2',z='3',qx='0',qy='0',qz='0',qw='1',overlap='.9',rmse_m='.1',plane_count='500',plane_ratio='.01',**{'eig'+str(i):str(i*.1) for i in range(6)})
    def test_approval(self):
        q=dict(best=dict(offset=[0,0,0,0],support_0p5=.9),distinct_runner_up=dict(offset=[1,0,0,0],support_0p5=.8),distinct_margin=.1,startup_screen_pass=True)
        self.assertEqual(decision(q,self.r),(True,'approved'))
        q['startup_screen_pass']=False
        with self.assertRaises(ValueError):decision(q,self.r)
    def test_ambiguity(self):
        q=ambiguous_fixture(self.r);self.assertFalse(q['approved']);self.assertEqual(q['reason'],'ambiguous')
    def test_record_exact_timestamp_and_reject(self):
        r=record(self.row,int(self.row['stamp_ns']),'b'*64,self.manifest,self.spec)
        z=json.loads(json.dumps(r));self.assertEqual(canonical_stamp(z['stamp_ns']),1764590368709595203);validate(z,self.spec);self.assertIsNone(z['measurement']['covariance_6x6']);self.assertFalse(z['fusion_eligible'])
        self.row.update(accepted='0',observation_valid='0',reason='low_overlap')
        r=record(self.row,int(self.row['stamp_ns']),'b'*64,self.manifest,self.spec)
        self.assertIsNone(r['measurement'])
    def test_bad_frame_or_covariance_or_time(self):
        r=record(self.row,int(self.row['stamp_ns']),'b'*64,self.manifest,self.spec)
        for key,value in [('parent_frame','enu'),('child_frame','lidar'),('stamp_ns',1764590368709595203),('fusion_eligible',True)]:
            z=copy.deepcopy(r);z[key]=value
            with self.assertRaises(ValueError):validate(z,self.spec)
        z=copy.deepcopy(r);z['measurement']['covariance_6x6']=[0]*36
        with self.assertRaises(ValueError):validate(z,self.spec)
        with self.assertRaises(ValueError):record(self.row,int(self.row['stamp_ns'])+1,'b'*64,self.manifest,self.spec)
if __name__=='__main__':unittest.main()
