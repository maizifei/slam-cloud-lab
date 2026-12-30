"""DS6-A reviewed native gate regression, using archived receipts only."""
import copy
import unittest
from unittest.mock import patch

from datasets import runtime_native as runtime


class RuntimeGateTests(unittest.TestCase):
    def test_frozen_pair(self):
        plan, _ = runtime.result_plan()
        self.assertEqual({(r["dataset"], r["sequence"]) for r in plan["cases"]}, set(runtime.REVIEWED))
        self.assertEqual(plan["rate"], 1)
        self.assertFalse(plan["promotion"])

    def test_reject_incompatible_transport(self):
        plan, _ = runtime.result_plan()
        plan["cases"][0]["transport"] = "native-1hz"
        with patch.object(runtime.native, "resolve", return_value=plan):
            with self.assertRaises(ValueError):
                runtime.result_plan()

    def test_reject_data_preparation_as_generic_admission(self):
        prep = runtime.verify()
        prep["generic_execution"] = True
        with patch.object(runtime, "verify", return_value=prep):
            with self.assertRaises(ValueError):
                runtime.result_plan()

    def test_compare_manifest(self):
        for case in runtime.REVIEWED:
            archived = runtime.archived_manifest(*case)
            self.assertTrue(runtime.check_manifest(archived, archived))
            for field in ("roles", "observation", "topic_inventory", "contract_key"):
                altered = copy.deepcopy(archived)
                altered[field] = {}
                with self.assertRaises(ValueError):
                    runtime.check_manifest(altered, archived)
            for field in ("calibration.json", "sensors/metadata.yaml"):
                altered = copy.deepcopy(archived)
                altered["files"][field] = "unknown"
                with self.assertRaises(ValueError):
                    runtime.check_manifest(altered, archived)
            altered = copy.deepcopy(archived)
            bag = next(k for k in altered["files"] if k.endswith(".db3"))
            altered["files"][bag] = "changed"
            if case[0] == "msn-de":
                with self.assertRaises(ValueError):
                    runtime.check_manifest(altered, archived)
            else:
                self.assertFalse(runtime.check_manifest(altered, archived))


if __name__ == "__main__":
    unittest.main()
