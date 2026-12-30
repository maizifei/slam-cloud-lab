"""Regression on the real archived DS5 data scope; no ROS runtime fixtures."""
import copy
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

from datasets import runtime_extension as ext


class ExtensionGateTests(unittest.TestCase):
    def test_exact_reviewed_scope(self):
        p = ext.result_plan()
        self.assertEqual(len(p["cases"]), 3)
        self.assertEqual({(c["dataset"], c["sequence"]) for c in p["cases"]}, set(ext.REVIEWED))
        self.assertFalse(set(ext.REVIEWED) & set(ext.native.HISTORY))
        self.assertEqual(p["rate"], 1)
        self.assertFalse(p["historical_stamp_parity_claimed"])
        self.assertFalse(p["promotion"])
        self.assertFalse(p["generic_execution"])

    def test_no_i2nav_gate_relaxation(self):
        b = ext.result_plan()["blocked"][0]
        self.assertEqual(b["status"], "blocked_immutable_B2_recovery_payload_mismatch")
        self.assertEqual(set(b["changed_payload"]), {"conversion.json"})
        self.assertFalse(b["runtime_scheduled"])

    def test_all_ds5_manifest_fields_and_rtk_db_variability_policy(self):
        with tempfile.TemporaryDirectory() as td, patch.object(ext, "OUT", Path(td)):
            for k in ext.REVIEWED:
                a = ext.archived_manifest(k)
                ext.compare_bundle(a, a)
                for field in ("contract_key", "observation", "topic_inventory", "reference_scope"):
                    b = copy.deepcopy(a)
                    b[field] = "tamper"
                    with self.assertRaises(ValueError):
                        ext.compare_bundle(b, a)
                for path in a["files"]:
                    b = copy.deepcopy(a)
                    b["files"][path] = "tamper"
                    if k[0] == "rtk-slam" and path.endswith(".db3"):
                        report = ext.compare_bundle(b, a)
                        self.assertFalse(report["archive_db_bytes_match"])
                        self.assertTrue(report["rtk_db_byte_variability_allowed"])
                    else:
                        with self.assertRaises(ValueError):
                            ext.compare_bundle(b, a)

    def test_reference_not_exposed(self):
        for k in ext.REVIEWED:
            a = ext.archived_manifest(k)
            v = {k: a[k] for k in ("dataset", "sequence", "contract_key", "roles", "observation", "topic_inventory")}
            v["files"] = {k: h for k, h in a["files"].items() if k.startswith("sensors/") or k == "calibration.json"}
            ext.compare_input(v, a)
            ref = next(k for k in a["files"] if k.startswith("reference/"))
            v["files"][ref] = a["files"][ref]
            with self.assertRaises(ValueError):
                ext.compare_input(v, a)

    def test_reject_promoted_preparation(self):
        p = ext.verify_all()
        p["generic_execution"] = True
        with patch.object(ext, "verify_all", return_value=p):
            with self.assertRaises(ValueError):
                ext.result_plan()


if __name__ == "__main__":
    unittest.main()
