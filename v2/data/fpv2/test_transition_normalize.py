import json,tempfile,unittest,zipfile,os,sys,subprocess,hashlib
from unittest.mock import patch
from pathlib import Path
from transition_normalize import validate,prior,REQ,read,ORIGINAL,c,map_checkpoint
class TransitionNormalizeTests(unittest.TestCase):
    def test_request_scope(self):
        r=read(REQ);validate(r);r['promotion']=True
        with self.assertRaises(ValueError):validate(r)
    def test_retry_only_changes_identity(self):
        r=read(REQ);original=read(ORIGINAL)
        self.assertEqual({k:r[k] for k in original if k!='experiment_id'},
                         {k:v for k,v in original.items() if k!='experiment_id'})
        r['failed_run']+=1
        with self.assertRaises(ValueError):validate(r)
    def test_archive_helper_resolves_from_clean_workdir(self):
        # Reproduce CLI's isolated import path; no cwd/ambient PYTHONPATH shortcut.
        code="""import sys,os,tempfile,hashlib
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,sys.argv[1])
import transition_normalize as t
assert Path(t.map_checkpoint.__file__).resolve()==Path(sys.argv[1]).resolve().parents[1]/'map_checkpoint.py'
from unittest.mock import Mock
def fake(repo,aid,path,digest):
    assert repo=='test/repo' and aid==42 and digest=='sha256:'+'a'*64
    path.write_bytes(b'known evidence')
with patch.object(t.map_checkpoint,'gh_download',side_effect=fake),patch.dict(os.environ,{'GITHUB_REPOSITORY':'test/repo'}):
    p=t.c.fetch_zip({'id':42,'digest':'sha256:'+'a'*64},Path.cwd())
    assert p.read_bytes()==b'known evidence'
"""
        with tempfile.TemporaryDirectory() as d:
            subprocess.run([sys.executable,'-I','-c',code,str(REQ.parent)],cwd=d,check=True)
    def test_prior_gate(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'prior.zip'
            with zipfile.ZipFile(p,'w') as z:
                for n,v in [('qualification',dict(experiment_id='V2-P1-06-C4-A',audit_complete=False,payload_decode_pass=True,wire_schema_matches_parking=True,promotion=False)),('source-receipt',{}),('bag_audit',{}),('calibration',{})]:z.writestr(n+'.json',json.dumps(v))
            with zipfile.ZipFile(p) as z:
                with self.assertRaises(ValueError):prior(z,read(REQ))
