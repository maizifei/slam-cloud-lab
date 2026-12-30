"""Regression for reviewed plan routing; no workflow dispatch or network."""
from copy import deepcopy
import unittest

from datasets.benchmark import (ASSETS, CANDIDATES, CANDIDATE_WORKFLOW,
                                NATIVE, PROFILE, REQUEST, RETRY, RETRY_WORKFLOW,
                                prepare_plan)
from datasets.cli import CATALOG, LEGACY, read


def evidence_fixture():
    def row(key, status, **values):
        return dict(dataset=key[0], sequence=key[1], status=status,
                    runtime_admission=False, **values)
    return {
        "promotion": False, "generic_execution": False,
        "native": [row(k, "verified_frozen_replay", contract_key="fixture",
                       scope="frozen scope") for k in NATIVE],
        "candidate": [
            *[row(k, "verified_candidate_bundle", source_verified=True,
                  data_preparation_pass=True) for k in CANDIDATES],
            row(RETRY, "qualification_failed", source_verified=False,
                data_preparation_pass=False)],
        "geometry": [row(k, "verified_geometry_consumer", mode=v[1],
                         map_session=v[2], query_count=32 if v[1] == "d07" else 24)
                     for k, v in ASSETS.items()],
    }


class BenchmarkPlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry, cls.legacy = read(CATALOG), read(LEGACY)

    def setUp(self):
        self.request = read(REQUEST)
        self.evidence = evidence_fixture()

    def plan(self):
        return prepare_plan(self.request, self.registry, self.legacy, self.evidence)

    def test_all_reviewed_routes(self):
        doc = self.plan()
        self.assertEqual(len(doc["cases"]), 9)
        self.assertEqual(len(doc["workflow_groups"]), 4)
        self.assertTrue(all(doc[k] is False for k in (
            "dispatch_performed", "execution_authorized", "generic_execution", "promotion")))
        self.assertTrue(all(r["execution_authorized"] is False and
                            r["runtime_admission"] is False and
                            r["formal_accuracy_promotion"] is False for r in doc["cases"]))
        self.assertEqual(doc["cases"][1]["sequence"], "07_1128_outdoor_campus")
        retry = doc["cases"][-1]
        self.assertEqual(retry["workflow"], RETRY_WORKFLOW)
        self.assertEqual(retry["evidence_status"], "qualification_failed")
        self.assertTrue(retry["retry_requires_review"])
        candidate_group = next(g for g in doc["workflow_groups"]
                               if g["workflow"] == CANDIDATE_WORKFLOW)
        self.assertFalse(candidate_group["all_fixed_cases_requested"])
        self.assertFalse(candidate_group["per_case_dispatch_inputs"])
        self.assertTrue(candidate_group["includes_failed_ds6_fp_v2_route"])

    def test_subset_plan_never_grants_subset_dispatch(self):
        self.request["cases"] = self.request["cases"][:1]
        doc = self.plan()
        group = doc["workflow_groups"][0]
        self.assertFalse(group["all_fixed_cases_requested"])
        self.assertFalse(group["per_case_dispatch_inputs"])
        self.assertEqual(len(group["fixed_workflow_cases"]), 2)

    def test_duplicate_alias_refused(self):
        item = deepcopy(self.request["cases"][1])
        item["sequence"] = "07_1128_outdoor_campus"
        self.request["cases"] = [item, self.request["cases"][1]]
        with self.assertRaisesRegex(ValueError, "duplicate canonical"):
            self.plan()

    def test_existing_legacy_data_not_native_admission(self):
        self.request["cases"][0]["sequence"] = "construction_seq1"
        with self.assertRaisesRegex(ValueError, "unreviewed native"):
            self.plan()

    def test_native_profile_locked(self):
        self.request["cases"][0]["profile"] = PROFILE + "-other"
        with self.assertRaisesRegex(ValueError, "route/profile"):
            self.plan()

    def test_geometry_pair_locked(self):
        self.request["cases"][2]["map_session"] = "circle_day_fwd_rev_10"
        with self.assertRaisesRegex(ValueError, "map/query pair"):
            self.plan()

    def test_geometry_cannot_request_estimator(self):
        self.request["cases"][3]["track"] = "online_map"
        with self.assertRaisesRegex(ValueError, "geometry track"):
            self.plan()

    def test_fpv2_cannot_use_verified_candidate_route(self):
        self.request["cases"][-1]["operation"] = "candidate_prepare"
        with self.assertRaisesRegex(ValueError, "unreviewed candidate preparation"):
            self.plan()

    def test_fpv2_retry_requires_failed_status(self):
        self.evidence["candidate"][-1]["status"] = "verified_candidate_bundle"
        with self.assertRaisesRegex(ValueError, "recorded failed"):
            self.plan()

    def test_missing_receipt_fails_closed(self):
        self.evidence["native"] = []
        with self.assertRaisesRegex(ValueError, "missing or duplicate"):
            self.plan()

    def test_receipt_admission_refused(self):
        self.evidence["native"][0]["runtime_admission"] = True
        with self.assertRaisesRegex(ValueError, "runtime admission"):
            self.plan()

    def test_no_unsafe_options(self):
        self.request["execution_authorized"] = True
        with self.assertRaisesRegex(ValueError, "invalid DS7 request"):
            self.plan()

    def test_evidence_promotion_refused(self):
        self.evidence["promotion"] = True
        with self.assertRaisesRegex(ValueError, "unsafe qualification"):
            self.plan()


if __name__ == "__main__":
    unittest.main()
