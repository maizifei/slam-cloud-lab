import copy, tempfile, unittest, json, hashlib
from pathlib import Path
from datasets.asset_contract import validate,verify_payload
from datasets.i2nav_recovery import reconcile, FROZEN, sha
from datasets.cli import read

class Tests(unittest.TestCase):
    def test_asset_view(self):
        m={"schema_version":1,"dataset":"demo","query_session":"q","map_session":"m","frame_status":"unverified","independence":"unverified","promotion":False,
           "assets":[{"role":r,"path":r+"/x","sha256":hashlib.sha256(b"x").hexdigest(),"bytes":1,"access":a} for r,a in [("map","consumer"),("query","consumer"),("reference","evaluator")]]}
        v=validate(m);self.assertEqual([a["role"] for a in v["consumer"]],["map","query"])
        for field,val in [("access","consumer"),("path","../x")]:
            bad=copy.deepcopy(m);bad["assets"][2][field]=val
            with self.assertRaises(ValueError):validate(bad)
        with tempfile.TemporaryDirectory() as t:
            p=Path(t)
            for a in m["assets"]:
                q=p/a["path"];q.parent.mkdir();q.write_bytes(b"x")
            verify_payload(p,m["assets"]);(p/"reference/x").write_bytes(b"y")
            with self.assertRaises(ValueError):verify_payload(p,m["assets"])

    def test_exact_reconciliation(self):
        with tempfile.TemporaryDirectory() as t:
            p=Path(t);root=p/"ready";root.mkdir()
            a=read(FROZEN);a["gnss_lever_I_m"][1]=0.047601323343888495
            (root/"contract.json").write_text(json.dumps(a));(root/"bag").write_bytes(b"bag")
            (root/"sha256.json").write_text(json.dumps({k:sha(root/k) for k in ("contract.json","bag")}))
            lock={"contract.json":sha(FROZEN),"bag":sha(root/"bag")}
            reconcile(root,FROZEN,lock,p/"evidence.json")
            self.assertEqual(sha(root/"contract.json"),lock["contract.json"])
            (root/"bag").write_bytes(b"bad")
            with self.assertRaises(ValueError):reconcile(root,FROZEN,lock,p/"evidence.json")
if __name__=="__main__": unittest.main()
