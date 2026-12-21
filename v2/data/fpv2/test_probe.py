import base64,unittest,json
from pathlib import Path
from probe import parse_config,choose,inventory,ProbeFailure,validate_req
class TestProbe(unittest.TestCase):
    def test_config(self):
        raw='[gdrive]\ntype = drive\nroot_folder_id = test\n'
        self.assertEqual(parse_config(raw,'gdrive')[1],'test')
        self.assertEqual(parse_config(base64.b64encode(raw.encode()).decode(),'gdrive')[1],'test')
        for bad in ('','[other]\ntype = drive\n','[gdrive]\ntype = onedrive\n'):
            with self.assertRaises(ProbeFailure):parse_config(bad,'gdrive')
    def test_selection(self):
        r=json.loads(Path(__file__).with_name('c1-request.json').read_text());validate_req(r)
        paths=[('traj/a.txt',500),('traj/b.txt',50),('map/map.7z',1),('s2.7z',150),('s1.7z',100),('s3.7z',r['max_sensor_bytes']+1)]
        a=inventory([dict(Path=p,IsDir=False,Size=n) for p,n in paths]);self.assertEqual(tuple(x['path'] for x in choose(a,r)),('traj/b.txt','s1.7z'))
        with self.assertRaises(ProbeFailure):choose(a[:2],r)
        with self.assertRaises(ProbeFailure):inventory([dict(Path='../leak',IsDir=False,Size=1)])
if __name__=='__main__':unittest.main()
