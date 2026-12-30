import copy
import unittest
from unittest.mock import patch
from datasets.execute import gate, verify_receipt, REQUEST, TRANSLATED
from datasets.cli import LEGACY, read

class ExecuteTests(unittest.TestCase):
    def test_explicit_scope(self):
        req, trans = read(REQUEST), read(TRANSLATED)
        plan = {"legacy_request": trans, "legacy_plan": {"cases": trans["cases"], "algorithm_build": False},
                "execution_authorized": False, "promotion": False}
        with patch("datasets.execute.prepare_plan", return_value=plan):
            self.assertTrue(gate(req, trans, {}, {})["reviewed_data_only_execution"])
            with self.assertRaises(ValueError):
                gate(req, dict(trans, experiment_id="changed"), {}, {})
            with self.assertRaises(ValueError):
                gate(dict(req, experiment_id="DS-other"), trans, {}, {})

    def test_receipt_parity_and_rejection(self):
        locked = read(LEGACY)
        spec = locked["datasets"]["rtk-slam"]
        seq = "construction_seq2"
        case = {"dataset": "rtk-slam", "sequence": seq, "key": "a"*64, "snapshot": spec["snapshot"],
                "provider": spec["provider"], "normalizer": spec["normalizer"], "mode": "cold"}
        identity = {"dataset": case["dataset"], "sequence": seq, "contract_key": case["key"]}
        counts = {spec["topics"][r]: n for r,n in zip(("lidar","imu","gnss"),spec["sequences"][seq]["counts"])}
        manifest = dict(identity, schema_version=1, conversion_snapshot=case["snapshot"], provider=case["provider"],
                        normalizer=case["normalizer"], roles=spec["topics"], reference_scope=spec["reference_scope"],
                        reference_evaluation_only=True, files={"sensors/bag.db3":"x","reference/truth":"y"},
                        topic_inventory={t:{"count":n} for t,n in counts.items()})
        comparison = dict(identity, bundle_pass=True,input_reference_isolation=True,algorithm_build=False,promotion=False,topic_counts=counts)
        self.assertTrue(verify_receipt(case,manifest,comparison,locked)["bundle_pass"])
        for field,value in [("contract_key","b"*64),("promotion",True),("topic_counts",{}),("bundle_pass",False)]:
            with self.subTest(field=field),self.assertRaises(ValueError):
                verify_receipt(case,manifest,dict(comparison,**{field:value}),locked)
        with self.assertRaises(ValueError):
            verify_receipt(case,dict(manifest,reference_evaluation_only=False),comparison,locked)

if __name__ == "__main__":
    unittest.main()
