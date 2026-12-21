import copy,unittest
from full_r4 import resolve,verify,REQUEST,LOCK,read,HERE,exact_logical
class R4Tests(unittest.TestCase):
    def setUp(self):
        self.plan=resolve(read(REQUEST))
        self.snap=read(HERE/'r3-current-logical-fixture.json')
        self.files={'sensors/converted_0.db3':self.snap['file_sha256'],'sensors/metadata.yaml':self.snap['metadata_sha256']}
    def test_real_r3_snapshot_matches_verified_r2_lock(self):
        self.assertTrue(verify(self.plan,self.snap,self.files)['semantic_equal'])
    def test_one_nanosecond_is_rejected(self):
        for topic in self.snap['logical']['topics']:
            for field in ('first_record_ns','last_record_ns'):
                s=copy.deepcopy(self.snap);s['logical']['topics'][topic][field]+=1
                with self.assertRaises(ValueError):verify(self.plan,s,self.files)
    def test_float_is_rejected(self):
        s=copy.deepcopy(self.snap);s['logical']['topics']['/livox/imu']['first_record_ns']=float(s['logical']['topics']['/livox/imu']['first_record_ns'])
        with self.assertRaises(ValueError):verify(self.plan,s,self.files)
    def test_digest_changes_rejected(self):
        s=copy.deepcopy(self.snap);s['logical']['ordered_global_sha256']='changed'
        with self.assertRaises(ValueError):verify(self.plan,s,self.files)
        with self.assertRaises(ValueError):verify(self.plan,self.snap,dict(self.files,**{'sensors/converted_0.db3':'changed'}))
if __name__=='__main__':unittest.main()
