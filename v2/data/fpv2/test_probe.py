import base64,unittest,json
from pathlib import Path
from probe import parse_config,choose,inventory,release_view,ProbeFailure,validate_req
class TestProbe(unittest.TestCase):
    def test_config(self):
        raw='[gdrive]\ntype = drive\nroot_folder_id = test\n'
        self.assertEqual(parse_config(raw,'gdrive')[1],'test')
        self.assertEqual(parse_config(base64.b64encode(raw.encode()).decode(),'gdrive')[1],'test')
        for bad in ('','[other]\ntype = drive\n','[gdrive]\ntype = onedrive\n'):
            with self.assertRaises(ProbeFailure):parse_config(bad,'gdrive')
    def test_retry_request_and_missing_secret(self):
        original=json.loads(Path(__file__).with_name('c1-request.json').read_text())
        retry=json.loads(Path(__file__).with_name('c1-retry.json').read_text())
        self.assertEqual(retry['experiment_id'],'V2-P1-06-C1-R')
        self.assertEqual({k:v for k,v in original.items() if k!='experiment_id'},{k:v for k,v in retry.items() if k!='experiment_id'})
        validate_req(original);validate_req(retry)
        with self.assertRaisesRegex(ProbeFailure,'expected GOOGLEDRIVE_RCLONE_CONFIG Secret not present'):parse_config('','gdrive')
        with self.assertRaises(ProbeFailure):validate_req(dict(retry,remote='other'))
    def test_scoped_wrapper(self):
        req=json.loads(Path(__file__).with_name('c1-r2-request.json').read_text())
        validate_req(req)
        rows=inventory([dict(Path=p,IsDir=False,Size=n) for p,n in [('release/Traj/a.txt',30),('release/MAP/p.7z',100),('release/sequence.7z',1000)]])
        parent,items=release_view(rows);self.assertEqual(parent,'release')
        small,archive=choose(items,req);self.assertEqual(small['source_path'],'release/Traj/a.txt');self.assertEqual(archive['source_path'],'release/sequence.7z')
        with self.assertRaises(ProbeFailure):release_view(rows+[dict(rows[0],path='another/traj/a.txt'),dict(rows[1],path='another/map/p.7z')])
        with self.assertRaises(ProbeFailure):release_view(rows[:1])
    def test_selection(self):
        r=json.loads(Path(__file__).with_name('c1-request.json').read_text());validate_req(r)
        paths=[('traj/a.txt',500),('traj/b.txt',50),('map/map.7z',1),('s2.7z',150),('s1.7z',100),('s3.7z',r['max_sensor_bytes']+1)]
        a=inventory([dict(Path=p,IsDir=False,Size=n) for p,n in paths]);self.assertEqual(tuple(x['path'] for x in choose(a,r)),('traj/b.txt','s1.7z'))
        with self.assertRaises(ProbeFailure):choose(a[:2],r)
        with self.assertRaises(ProbeFailure):inventory([dict(Path='../leak',IsDir=False,Size=1)])
if __name__=='__main__':unittest.main()
