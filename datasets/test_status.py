"""Status joins use actual catalog structure and synthetic verified-row fixtures."""
from copy import deepcopy
import unittest

from datasets.status import overview, select_view, markdown
from datasets.cli import CATALOG, LEGACY, read


def fixture():
    def row(dataset, sequence, status, **fields):
        return dict(dataset=dataset, sequence=sequence, status=status,
                    runtime_admission=False, **fields)
    old = {"generic_execution": False, "promotion": False, "cases": [
        row("rtk-slam", "construction_seq2", "verified_legacy_bundle"),
        row("i2nav-robot", "building00", "verified_legacy_bundle"),
        row("fpv2", "legged_transition00", "verified_sensor_only"),
    ]}
    latest = {"generic_execution": False, "promotion": False,
              "native": [
                  row("rtk-slam", "construction_seq2", "verified_frozen_replay",
                      replay_pass=True, adapter="runtime_native"),
                  row("i2nav-robot", "building00", "verified_compatibility_replay",
                      replay_pass=True, adapter="i2nav_compat")],
              "geometry": [row("mag4d", "circle_day_fwd_rev_02",
                               "verified_geometry_consumer", mode="d07")],
              "candidate": [row("fpv2", "ugv_transition00", "verified_gnss_candidate")]}
    return old, latest


class StatusTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.registry, cls.legacy = read(CATALOG), read(LEGACY)

    def setUp(self):
        self.old, self.latest = fixture()

    def build(self):
        return overview(self.registry, self.legacy, self.old, self.latest)

    def test_separate_layers_and_all_discovery_rows(self):
        doc = self.build()
        self.assertEqual(len(doc["rows"]), doc["catalog_summary"]["sequences"])
        self.assertEqual(doc["qualification_summary"]["preparation"], 3)
        self.assertEqual(doc["qualification_summary"]["native"], 2)
        self.assertEqual(doc["qualification_summary"]["geometry"], 1)
        self.assertEqual(doc["qualification_summary"]["candidate"], 1)
        self.assertFalse(doc["generic_execution"])
        self.assertFalse(doc["promotion"])
        fp = select_view(doc, "fpv2", "ugv_transition00", self.registry)[0]
        self.assertIsNone(fp["preparation"])
        self.assertIsNone(fp["native"])
        self.assertEqual(fp["candidate"]["status"], "verified_gnss_candidate")
        self.assertEqual(fp["reviewed_operation_types"], [])
        i2 = select_view(doc, "i2nav-robot", "building00", self.registry)[0]
        self.assertEqual(i2["reviewed_operation_types"], ["i2nav_compat_replay"])

    def test_alias_filter(self):
        doc = self.build()
        row = select_view(doc, "msn-de", "campus_07", self.registry)[0]
        self.assertEqual(row["sequence"], "07_1128_outdoor_campus")
        self.assertIsNone(row["native"])

    def test_duplicate_qualification_rejected(self):
        self.latest["native"].append(deepcopy(self.latest["native"][0]))
        with self.assertRaisesRegex(ValueError, "duplicate qualification"):
            self.build()

    def test_unprepared_native_rejected(self):
        self.old["cases"].pop(0)
        with self.assertRaisesRegex(ValueError, "missing prepared"):
            self.build()

    def test_admission_in_receipt_rejected(self):
        self.latest["geometry"][0]["runtime_admission"] = True
        with self.assertRaisesRegex(ValueError, "unsafe qualification status"):
            self.build()

    def test_evidence_policy_rejected(self):
        self.latest["generic_execution"] = True
        with self.assertRaisesRegex(ValueError, "unsafe qualification evidence"):
            self.build()

    def test_markdown_explicit_boundaries(self):
        doc = self.build()
        text = markdown(doc)
        self.assertIn("No generic execution or accuracy promotion", text)
        self.assertIn("Actual replays", text)
        text = markdown(doc, select_view(doc, "fpv2", None, self.registry))
        self.assertIn("verified_gnss_candidate", text)


if __name__ == "__main__":
    unittest.main()
