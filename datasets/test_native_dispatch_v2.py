"""Native v2 request binding and immutable historical receipt policy."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

from datasets.cli import ROOT
from datasets import native_dispatch as nd
from datasets import native_dispatch_v2 as dv2


class NativeDispatchV2Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        original = nd.original_plan("runtime_native")["cases"]
        cls.row = dict(next(c for c in original if (c["dataset"], c["sequence"]) ==
                            ("rtk-slam", "construction_seq2")), adapter="runtime_native")
        cls.env = {v: str(cls.row[k]) for k, v in nd.FIELDS.items()}

    def fixture(self, td):
        req = Path(td) / "request.json"
        req.write_text('{"test_fixture":"versioned request bytes"}\n')
        plan = {"promotion": False, "generic_execution": False, "native_count": 1,
                "native_matrix": {"include": [self.row]}, "request_sha256": nd.sha(req),
                "i2nav_matrix": {"include": [{"dataset": "i2nav-robot", "sequence": "building00"}]},
                "i2nav_count": 1}
        pp = Path(td) / "plan.json"
        pp.write_text(json.dumps(plan))
        return req, pp, plan

    def test_historical_route_bound_to_versioned_request(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as td:
            req, pp, plan = self.fixture(td)
            row, gate = dv2.bound_selection(plan, pp, req, self.env)
            self.assertEqual(row, self.row)
            self.assertEqual(gate["dispatch_plan_sha256"], nd.sha(pp))
            self.assertEqual(gate["request_sha256"], nd.sha(req))
            self.assertFalse(gate["promotion"])

    def test_request_digest_mandatory_and_exact(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as td:
            req, pp, plan = self.fixture(td)
            missing = dict(plan)
            missing.pop("request_sha256")
            with self.assertRaises(ValueError):
                dv2.bound_selection(missing, pp, req, self.env)
            req.write_text('{"changed":true}\n')
            with self.assertRaises(ValueError):
                dv2.bound_selection(plan, pp, req, self.env)

    def test_i2nav_or_unselected_row_cannot_enter_native_adapter(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as td:
            req, pp, plan = self.fixture(td)
            env = dict(self.env, DATASET="i2nav-robot", SEQUENCE="building00")
            with self.assertRaises(ValueError):
                dv2.bound_selection(plan, pp, req, env)
            no_native = dict(plan, native_count=0, native_matrix={"include": []})
            with self.assertRaises(ValueError):
                dv2.bound_selection(no_native, pp, req, self.env)

    def test_original_historical_runtime_commands(self):
        for action in ("prepare", "validate"):
            self.assertEqual(nd.command_for(action, self.row)[1:], [str(nd.RUNNER), action])
        for action in ("case-check", "publish", "restore", "finish"):
            self.assertEqual(nd.command_for(action, self.row)[1:], ["-m", "datasets.runtime_native", action])

    def test_finished_receipt_requires_historical_parity(self):
        with tempfile.TemporaryDirectory(dir=ROOT) as td:
            req, pp, plan = self.fixture(td)
            row, gate = dv2.bound_selection(plan, pp, req, self.env)
            receipt = dict(dataset=row["dataset"], sequence=row["sequence"], contract_key=row["key"],
                           native_frozen_revision=row["snapshot"], explicit_reviewed_replay=True,
                           replay_pass=True, evaluation_pass=True, association_pass=True,
                           reference_excluded_during_replay=True, promotion=False, generic_execution=False,
                           historical_semantic_pass=True, scope="test fixture")
            rf = Path(td) / "ds6-runtime-receipt.json"
            rf.write_text(json.dumps(receipt))
            result = dv2.finish_receipt(row, gate, rf)
            self.assertTrue(result["historical_stamp_parity_claimed"])
            self.assertEqual(result["underlying_runtime_receipt_sha256"], nd.sha(rf))
            receipt["historical_semantic_pass"] = False
            rf.write_text(json.dumps(receipt))
            with self.assertRaises(ValueError):
                dv2.finish_receipt(row, gate, rf)


if __name__ == "__main__":
    unittest.main()
