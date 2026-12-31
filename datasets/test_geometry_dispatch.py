"""Offline geometry dispatch membership and compact receipt regression tests."""
from copy import deepcopy
import unittest

from datasets.geometry_dispatch import (TRUE_FLAGS, FALSE_FLAGS, check_receipt, select_case)


class GeometryDispatchTests(unittest.TestCase):
    def setUp(self):
        self.selection = dict(mode="d07", dataset="mag4d", sequence="circle_day_fwd_rev_02",
                              map_session="circle_day_fwd_rev_06")
        self.plan = {"geometry_matrix": {"include": [self.selection.copy()]},
                     "reviewed_scope": True, "execution_authorized": False,
                     "generic_execution": False, "promotion": False,
                     "request_sha256": "0" * 64}
        self.row = dict(self.selection, status="verified_geometry_consumer",
                        runtime_admission=False, query_count=32, receipt_artifact=123)
        self.evidence = {"generic_execution": False, "promotion": False, "geometry": [self.row]}
        self.actual = dict(mode="d07", dataset="mag4d",
                           query_session="circle_day_fwd_rev_02",
                           map_session="circle_day_fwd_rev_06", query_count=32,
                           frame_status="unverified", independence="unverified",
                           **{f: True for f in TRUE_FLAGS}, **{f: False for f in FALSE_FLAGS})
        self.archive = deepcopy(self.actual)

    def select(self):
        return select_case(self.plan, self.selection, self.evidence)

    def test_exact_selection_and_receipt(self):
        row = self.select()
        self.assertTrue(check_receipt(self.actual, self.archive, self.selection, row)
                        ["compact_receipt_exact_match"])

    def test_unsafe_plan_rejected(self):
        self.plan["generic_execution"] = True
        with self.assertRaisesRegex(ValueError, "invalid reviewed dispatch plan policy"):
            self.select()

    def test_unrequested_case_rejected(self):
        self.selection["mode"] = "jeplo"
        with self.assertRaisesRegex(ValueError, "not uniquely present"):
            self.select()

    def test_duplicate_request_matrix_rejected(self):
        self.plan["geometry_matrix"]["include"].append(self.selection.copy())
        with self.assertRaisesRegex(ValueError, "not uniquely present"):
            self.select()

    def test_unqualified_row_rejected(self):
        self.row["runtime_admission"] = True
        with self.assertRaisesRegex(ValueError, "unqualified geometry"):
            self.select()

    def test_wrong_map_session_receipt_rejected(self):
        self.actual["map_session"] = "circle_day_fwd_rev_10"
        with self.assertRaisesRegex(ValueError, "identity mismatch"):
            check_receipt(self.actual, self.archive, self.selection, self.select())

    def test_reference_exposure_rejected(self):
        self.actual["reference_excluded"] = False
        with self.assertRaisesRegex(ValueError, "boundary failed"):
            check_receipt(self.actual, self.archive, self.selection, self.select())

    def test_compact_receipt_drift_rejected(self):
        self.actual["unexpected_new_field"] = True
        with self.assertRaisesRegex(ValueError, "compact receipt differs"):
            check_receipt(self.actual, self.archive, self.selection, self.select())


if __name__ == "__main__":
    unittest.main()
