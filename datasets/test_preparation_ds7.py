"""Reject archive corruption, reference leakage and false admission."""
import hashlib
import json
import shutil
import tempfile
import unittest
from pathlib import Path
from datasets.preparation_ds7 import EVIDENCE, verify

class DS7Test(unittest.TestCase):
    def test_actual_outcomes(self):
        s=verify()
        self.assertEqual((s["passed_jobs"],len(s["native"]),len(s["geometry"]),len(s["candidate"])),(8,5,4,3))
        self.assertTrue(all(not r["runtime_admission"] for k in ("native","geometry","candidate") for r in s[k]))
        self.assertEqual(next(r for r in s["candidate"] if r["dataset"]=="fpv2")["fixed_candidate_counts"],{"left":159,"right":209})

    def mutated(self,aid,name,change,expected,rehash=True):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)/"DS7";shutil.copytree(EVIDENCE,root)
            p=root/str(aid)/name;r=json.loads(p.read_text());change(r);p.write_text(json.dumps(r))
            if rehash:
                lock=root/"lock.json";l=json.loads(lock.read_text())
                l["artifacts"][str(aid)]["members"][name]=hashlib.sha256(p.read_bytes()).hexdigest()
                lock.write_text(json.dumps(l))
            with self.assertRaisesRegex(ValueError,expected):verify(root)

    def test_hash_corruption(self):
        self.mutated(18288981163,"receipt.json",lambda r:r.update(source_verified=False),"member hash mismatch",False)

    def test_exact_fp_endpoint(self):
        def change(r):r["gnss_transport"]["left"]["first_stamp_ns"]=str(int(r["gnss_transport"]["left"]["first_stamp_ns"])+1)
        self.mutated(18288981163,"receipt.json",change,"exact endpoint or payload mismatch")

    def test_no_false_historical_stamp_parity(self):
        self.mutated(18289089814,"evidence/native/comparison.json",lambda r:r.update(historical_stamp_parity_claimed=True),"historical parity misrepresented")

    def test_reference_leak(self):
        self.mutated(18289542944,"evidence/native/input-manifest.json",
                     lambda r:r["files"].update({"reference/GroundTruth.TXT":"a"*64}),"consumer reference leak")

if __name__=="__main__":unittest.main()
