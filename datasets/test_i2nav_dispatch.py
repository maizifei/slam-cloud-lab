"""The request-selected i2Nav runner only accepts the exact DS8 compatibility case."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from datasets import i2nav_dispatch as d
from datasets.i2nav_compat import resolved


class I2NavDispatchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.request = Path(self.tmp.name) / "request.json"
        self.request.write_text(json.dumps({"experiment_id": "DS-9-I2Nav-Unit"}))
        self.p = patch.object(d, "REQUEST", self.request)
        self.p.start()
        self.addCleanup(self.p.stop)
        self.compat = resolved()
        self.case = dict(dataset="i2nav-robot", sequence="building00",
                         id="i2nav-robot--building00", adapter="i2nav_compat",
                         key=self.compat["contract_key"], snapshot=self.compat["algorithm_revision"],
                         profile=self.compat["fusion_profile"])
        self.sha = d.digest(self.request)
        self.plan = dict(schema_version=1, experiment_id="DS-9-I2Nav-Unit",
                         request_sha256=self.sha, reviewed_scope=True,
                         execution_authorized=False, generic_execution=False, promotion=False,
                         i2nav_matrix={"include": [self.case]}, i2nav_count=1)

    def gate(self, plan=None, case=None, sha=None):
        return d.gate(self.request, self.plan if plan is None else plan,
                      self.case if case is None else case, self.sha if sha is None else sha)

    def test_exact_case(self):
        g = self.gate()
        self.assertTrue(g["dispatch_case_gate_pass"])
        self.assertFalse(g["runtime_admission"])
        self.assertFalse(g["underlying_replay_completed"])

    def test_wrong_digest(self):
        with self.assertRaises(ValueError):
            self.gate(sha="0" * 64)

    def test_joint_plan_and_matrix_drift(self):
        case = dict(self.case, snapshot="0" * 40)
        plan = dict(self.plan, i2nav_matrix={"include": [case]})
        with self.assertRaises(ValueError):
            self.gate(plan, case)

    def test_unreviewed_or_promoted_plan(self):
        for k in ("execution_authorized", "generic_execution", "promotion"):
            with self.subTest(k=k):
                with self.assertRaises(ValueError):
                    self.gate(dict(self.plan, **{k: True}))

    def test_non_selected_case(self):
        with self.assertRaises(ValueError):
            self.gate(case=dict(self.case, profile="other"))

    def test_duplicate_matrix_and_zero_case(self):
        for rows in ([], [self.case, copy.deepcopy(self.case)]):
            with self.subTest(rows=rows):
                with self.assertRaises(ValueError):
                    self.gate(dict(self.plan, i2nav_count=len(rows), i2nav_matrix={"include": rows}))


if __name__ == "__main__":
    unittest.main()
