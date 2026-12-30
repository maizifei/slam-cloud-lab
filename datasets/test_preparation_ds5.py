"""Regression of archived preparation evidence, including fail-closed behavior."""
import hashlib
import json
import shutil
import tempfile
import unittest
from pathlib import Path

from datasets.preparation import verify, verify_all
from datasets.preparation_ds5 import verify as verify_ds5, EVIDENCE


class PreparationDS5Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.previous = verify()

    def test_all_frozen_cases(self):
        result = verify_all()
        self.assertEqual(len(result["cases"]), 8)
        self.assertEqual(result["verified_legacy_bundles"], 6)
        self.assertEqual(result["real_legacy_consumer_handoffs"], 3)
        self.assertEqual(result["frozen_sample_query_count"], 104)
        self.assertEqual(len(result["asset_handoffs"]), 4)
        self.assertTrue(all(not row["runtime_admission"] for row in result["cases"]))
        self.assertFalse(result["generic_execution"])
        self.assertFalse(result["promotion"])

    def test_reject_changed_payload(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td) / "DS5"
            shutil.copytree(EVIDENCE, root)
            receipt = root / "18251546784/ds5-evidence/consumer-receipt.json"
            receipt.write_bytes(receipt.read_bytes() + b" ")
            with self.assertRaisesRegex(ValueError, "hash changed"):
                verify_ds5(self.previous, root)

    def test_reject_reference_exposure_even_with_updated_digest(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td) / "DS5"
            shutil.copytree(EVIDENCE, root)
            name = "ds5-evidence/input-manifest.json"
            aid = "18251546784"
            path = root / aid / name
            item = json.loads(path.read_text())
            item["files"]["reference/control_points.csv"] = "a" * 64
            path.write_text(json.dumps(item))
            lock_path = root / "lock.json"
            lock = json.loads(lock_path.read_text())
            lock["artifacts"][aid]["members"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
            lock_path.write_text(json.dumps(lock))
            with self.assertRaisesRegex(ValueError, "sensor/calibration-only"):
                verify_ds5(self.previous, root)

    def test_reject_promotion_even_with_updated_digest(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td) / "DS5"
            shutil.copytree(EVIDENCE, root)
            name = "asset-handoff.json"
            aid = "18248933894"
            path = root / aid / name
            item = json.loads(path.read_text())
            item["registration_ready"] = True
            path.write_text(json.dumps(item))
            lock_path = root / "lock.json"
            lock = json.loads(lock_path.read_text())
            lock["artifacts"][aid]["members"][name] = hashlib.sha256(path.read_bytes()).hexdigest()
            lock_path.write_text(json.dumps(lock))
            with self.assertRaisesRegex(ValueError, "invalid asset qualification"):
                verify_ds5(self.previous, root)


if __name__ == "__main__":
    unittest.main()
