import os,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from e06_b2e3b_replay import map_locks,admit_native,attest,STAGE,LOCK_SHA
from e06_b2e3b_native_score import nearest,mola_resources
from e06_b2e3b_compare import eq
import numpy as np

class NativeReplayTest(unittest.TestCase):
    def test_locks(self):
        d=map_locks()
        self.assertEqual(set(d),{'S4','S5'})
        for m,profiles in d.items():
            self.assertEqual(set(profiles),{'FULL','GRID75','GRID50','GRID25','CORE_ONLY'})
            for name,x in profiles.items():
                self.assertTrue(x['geometry_pass']);self.assertEqual(x['map_variant']['profile'],name)
                self.assertGreater(len(x['native_files']),0)
    def test_old_path_and_stage(self):
        with patch.dict(os.environ,{'E06_MAP_PROFILE':''}):
            self.assertEqual(admit_native('D03','S4',None,None,None),(None,None))
        d={'stage':'old'};attest(d,'S4',None);self.assertEqual(d,{'stage':'old'})
        v={'profile':'FULL'};attest(d,'S4',v);self.assertEqual(d,{'stage':STAGE+'-S4','map_variant':v,'native_map_lock_sha256':LOCK_SHA})
    def test_time_and_nearest(self):
        self.assertEqual(nearest(np.array([100,200],dtype=np.int64),198),200)
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'native-time.txt').write_text('User time (seconds): 3.25\nSystem time (seconds): 0.5\nElapsed (wall clock) time (h:mm:ss or m:ss): 1:02.3\nMaximum resident set size (kbytes): 1024\n')
            self.assertEqual(mola_resources(p),dict(user_cpu_s=3.25,system_cpu_s=.5,wall_s=62.3,rss_hwm_kib=1024))
        self.assertTrue(eq({'x':1.00000000001},{'x':1.0}));self.assertFalse(eq({'x':1.0},{'x':None}))
if __name__=='__main__':unittest.main()
