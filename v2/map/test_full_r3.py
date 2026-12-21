import copy,unittest
from full_r3 import resolve,verify,REQUEST,LOCK,read
class R3Tests(unittest.TestCase):
    def test_lock_and_container(self):
        plan=resolve(read(REQUEST));x=read(LOCK);s={k:x[k] for k in ('logical','metadata_sha256','version')};s['file_sha256']='fresh'
        files={'sensors/converted_0.db3':'fresh','sensors/metadata.yaml':s['metadata_sha256']}
        self.assertTrue(verify(plan,s,files)['semantic_equal'])
        t=copy.deepcopy(s);t['logical']['message_count']-=1
        with self.assertRaises(ValueError):verify(plan,t,files)
        with self.assertRaises(ValueError):verify(plan,s,dict(files,**{'sensors/converted_0.db3':'changed'}))
if __name__=='__main__':unittest.main()
