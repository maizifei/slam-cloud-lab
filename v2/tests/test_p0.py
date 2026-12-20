import copy,hashlib,json,pathlib,sys,tempfile,unittest,zipfile
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]))
from resolve import ROOT,read,resolve,canonical,digest
from archive import extract,allow_member,render_index
from map_checkpoint import unpack_checkpoint,sha
class PlanTests(unittest.TestCase):
 def setUp(self):
    self.catalog=read(ROOT/'v2/catalog.json');self.request=read(ROOT/'v2/requests/V2-P0-PLAN-A.json')
 def reject(self,fn):
    q=copy.deepcopy(self.request);fn(q)
    with self.assertRaises((ValueError,KeyError,TypeError)):resolve(q,self.catalog)
 def test_A(self):
    a=resolve(self.request,self.catalog)
    self.assertEqual(a['case_count'],24)
    self.assertEqual(len(set(c['id'] for c in a['cases'])),24)
    d=dict(a);h=d.pop('plan_sha256');self.assertEqual(h,digest(canonical(d)))
    self.assertEqual({x['dataset'] for x in a['cases']},{'rtk-slam','msn-de','i2nav-robot'})
 def test_select_one(self):
    self.request['datasets']=self.request['datasets'][2:]
    self.request['mode']='execute'
    a=resolve(self.request,self.catalog);self.assertEqual(a['case_count'],4);self.assertEqual(len(a['expected_artifacts']),5)
 def test_reject_invalid(self):
    edits=[lambda q:q['datasets'].append(q['datasets'][0]),lambda q:q['datasets'].clear(),
           lambda q:q['datasets'][0].update(candidate_sha='1'*40),
           lambda q:q['datasets'][0].update(baseline_sha='1'*40),
           lambda q:q['datasets'][0].update(gnss_hz=5),
           lambda q:q['datasets'][0].update(playback_rate=9),
           lambda q:q['datasets'][0].update(variants=['made_up']),
           lambda q:q['datasets'][0].update(sequences=['fake']),
           lambda q:q['datasets'][0].update(id='unknown'),
           lambda q:q.update(profile='lio_map_hf'),
           lambda q:q.update(profile='lio_map_gnss_hf'),
           lambda q:q.update(typo=True)]
    for fn in edits:self.reject(fn)
 def test_profile_conflict(self):
    self.catalog["profiles"]["lio_gnss_hf"]["disabled"].append("gnss")
    with self.assertRaises(ValueError):resolve(self.request,self.catalog)
 def test_catalog_drift(self):
    self.catalog["recipes"][0]["sequences"]=["fake"]
    self.request["datasets"][0]["sequences"]=["fake"]
    with self.assertRaises(ValueError):resolve(self.request,self.catalog)
 def test_duplicate_recipe(self):
    self.catalog['recipes'].append(copy.deepcopy(self.catalog['recipes'][0]))
    with self.assertRaises(ValueError):resolve(self.request,self.catalog)
 def test_changed_workflow(self):
    self.catalog['recipes'][0]['workflow_sha256']='0'*64
    with self.assertRaises(ValueError):resolve(self.request,self.catalog)
class ArchiveTests(unittest.TestCase):
 def test_extract(self):
    with tempfile.TemporaryDirectory() as t:
        p=pathlib.Path(t)
        with zipfile.ZipFile(p/'a.zip','w') as z:
            z.writestr('job/metrics.json','{"rmse":1.2}')
            z.writestr('job/adapter_params.yaml','graph: QR')
            z.writestr('job/map.pcd','raw')
            z.writestr('job/hf.log','log')
            z.writestr('../summary.json','{"bad":1}')
            z.writestr('job/source.json','{"refresh_token":"secret"}')
        r=extract(p/'a.zip',p/'out')
        self.assertEqual(len(r['files']),2);self.assertEqual(len(r['skipped_allowlisted']),1)
        self.assertFalse((p/'summary.json').exists());self.assertFalse((p/'out/job/map.pcd').exists())
 def test_browseable_index(self):
    with tempfile.TemporaryDirectory() as t:
        r={'id':1,'attempt':1,'name':'name | test','created_at':'2026','html_url':'https://github.com/owner/repo/actions/runs/1','head_branch':'main','head_sha':'a'*40,'conclusion':'success'}
        a={'id':2,'run_id':1,'attempt':1,'name':'metrics','url':'https://github.com/owner/repo/actions/runs/1/artifacts/2','archive_status':'compact_saved','compact_file_count':1,'expires_at':'2027','live':True,'experiment_id':'P0'}
        p=pathlib.Path(t);render_index(p,{'runs':[r],'artifacts':[a]})
        md=(p/'INDEX.md').read_text()
        self.assertIn('name \\| test',md);self.assertIn('runs/1/attempt-1.json',md);self.assertIn('artifacts/2/manifest.json',md)
 def test_run12_and_b2(self):
    for name in ['run12_all.json','shared-gate/binary-sha256.txt','legacy-revisions.json','run14dr1/historical_d_audit.json']:
        self.assertTrue(allow_member(name),name)
class MapCheckpointTests(unittest.TestCase):
 def test_verified_renewal(self):
    with tempfile.TemporaryDirectory() as t:
        p=pathlib.Path(t);dest=p/'out';dest.mkdir()
        with zipfile.ZipFile(p/'inner.zip','w') as z:z.writestr('map.pcd','fixture')
        data=(p/'inner.zip').read_bytes();spec={'artifacts':[{'id':123,'digest':sha(data)}]}
        with zipfile.ZipFile(p/'outer.zip','w') as z:
            z.writestr('artifact-123.zip',data);z.writestr('manifest.json',json.dumps(spec))
        unpack_checkpoint(p/'outer.zip',spec,dest);self.assertEqual((dest/'artifact-123.zip').read_bytes(),data)
        spec['artifacts'][0]['digest']='sha256:'+'0'*64
        with self.assertRaises(ValueError):unpack_checkpoint(p/'outer.zip',spec,dest)
if __name__=='__main__':unittest.main()
