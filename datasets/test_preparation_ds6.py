"""Reject corrupt or improperly promoted DS6 outcomes even if member hash is reset."""
import hashlib
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from datasets.preparation_ds6 import EVIDENCE, verify


class DS6ArchiveTests(unittest.TestCase):
    def test_actual_archive(self):
        r = verify()
        self.assertEqual((r["passed_jobs"],r["failed_jobs"]),(11,1))
        self.assertEqual(len(r["native"]),2)
        self.assertEqual(sum(x["query_count"] for x in r["geometry"]),104)
        self.assertEqual(sum(x["data_preparation_pass"] for x in r["candidate"]),2)
        self.assertTrue(all(not v["runtime_admission"] for cat in ("native","geometry","candidate") for v in r[cat]))

    def changed(self, aid, name, update, msg, reset_hash=True):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)/"DS6";shutil.copytree(EVIDENCE,root)
            p=root/str(aid)/name;obj=json.loads(p.read_text());update(obj);p.write_text(json.dumps(obj))
            if reset_hash:
                l=root/"lock.json";lock=json.loads(l.read_text())
                lock["artifacts"][str(aid)]["members"][name]=hashlib.sha256(p.read_bytes()).hexdigest()
                l.write_text(json.dumps(lock))
            with self.assertRaisesRegex(ValueError,msg):
                verify(root)

    def test_tampered_hash(self):
        self.changed(18285877635,"receipt.json",lambda r:r.update(source_verified=False),"member hash mismatch",False)

    def test_candidate_false_promotion(self):
        self.changed(18285046877,"receipt.json",lambda r:r.update(runtime_admission=True),"candidate scope changed")

    def test_evaluator_file_exposure(self):
        self.changed(18285769971,"evidence/native/input-manifest.json",
                     lambda r:r["files"].update({"reference/control_points.csv":"a"*64}),"consumer payload mismatch")

    def test_geometry_cannot_be_licensed_for_accuracy(self):
        self.changed(18284253072,"geometry-consumer.json",lambda r:r.update(formal_accuracy=True),"geometry gate failed")

    def test_native_association_gate(self):
        self.changed(18287232428,"evidence/native/association_audit.json",
                     lambda r:r["counts"]["GNSS_fixed"].update(association_rejected=1),"association receipt mismatch")


if __name__ == "__main__":
    unittest.main()
