"""Discovery registration draft must never create actual qualification."""
from copy import deepcopy
import unittest

from datasets.cli import ROOT, CATALOG, LEGACY, read
from datasets.onboarding_draft import validate_draft


class DraftTests(unittest.TestCase):
    def setUp(self):
        self.registry, self.legacy = read(CATALOG), read(LEGACY)
        self.draft = read(ROOT / "datasets/templates/onboarding-draft.example.json")

    def check(self):
        return validate_draft(self.draft, self.registry, self.legacy)

    def test_synthetic_example_structure_only(self):
        before = deepcopy(self.registry)
        result = self.check()
        self.assertEqual(self.registry, before)
        self.assertTrue(result["structural_validation_pass"])
        self.assertEqual(result["new_sequences"], 1)
        for flag in ("registry_modified", "provenance_content_verified", "payload_verified",
                     "runtime_admission", "generic_execution", "promotion"):
            self.assertFalse(result[flag])

    def test_existing_dataset_collision_rejected(self):
        self.draft["dataset"]["id"] = "rtk-slam"
        with self.assertRaisesRegex(ValueError, "already registered"):
            self.check()

    def test_legacy_route_claim_rejected(self):
        self.draft["dataset"]["sequences"][0]["bundle_route"] = "v2_data_legacy"
        with self.assertRaisesRegex(ValueError, "cannot claim"):
            self.check()

    def test_replay_claim_rejected(self):
        self.draft["dataset"]["sequences"][0]["stage"] = "historically_replayed"
        with self.assertRaisesRegex(ValueError, "cannot claim"):
            self.check()

    def test_duplicate_alias_rejected(self):
        self.draft["dataset"]["sequences"][0]["aliases"].append("example_seq_01")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.check()

    def test_missing_provenance_rejected(self):
        self.draft["dataset"]["source"]["lock"] = "absent"
        with self.assertRaisesRegex(ValueError, "invalid draft provenance"):
            self.check()

    def test_embedded_credentials_rejected(self):
        self.draft["dataset"]["source"]["url"] = "https://user:pw@example.invalid/"
        with self.assertRaisesRegex(ValueError, "without embedded credentials"):
            self.check()

    def test_extra_secret_field_rejected(self):
        self.draft["dataset"]["source"]["secret_value"] = "synthetic-value"
        with self.assertRaisesRegex(ValueError, "source schema"):
            self.check()


if __name__ == "__main__":
    unittest.main()
