import copy
import unittest
from datasets.cli import CATALOG, LEGACY, DOCUMENT, read, validate, lookup, resolve, select, markdown

class CatalogTests(unittest.TestCase):
    def setUp(self):
        self.reg = read(CATALOG)
        self.legacy = read(LEGACY)

    def test_counts_and_frozen_qualification(self):
        self.assertEqual(validate(self.reg,self.legacy)["datasets"],8)
        d = {x["id"]:len(x["sequences"]) for x in self.reg["datasets"]}
        self.assertEqual(d, {"rtk-slam":4,"msn-de":17,"i2nav-robot":10,"fpv2":27,"mag4d":14,"jeplo":5,"koide":4,"tiers":2})
        strict = select(self.reg,"lio_gnss_hf",True)
        self.assertEqual(len(strict),15)
        cases = select(self.reg,"lio_gnss_hf")
        self.assertEqual({(q["dataset"],q["sequence"]) for q in cases if q["status"]=="frozen_reproduced_diagnostic"},
                         {("i2nav-robot","building00"),("i2nav-robot","street02")})
        self.assertEqual(sum(bool(s["bundle_route"]) for d in self.reg["datasets"] for s in d["sequences"]),6)

    def test_alias_and_fail_closed(self):
        self.assertEqual(lookup(self.reg,"msn-de","campus_06")[1]["id"],"06_1128_outdoor_campus")
        self.assertFalse(resolve(self.reg,"msn-de","campus_06",legacy_bundle=True)["generic_execution"])
        with self.assertRaises(ValueError):
            resolve(self.reg,"fpv2","ugv_transition00",legacy_bundle=True)
        with self.assertRaises(ValueError):
            resolve(self.reg,"tiers","IndoorOffice1","global_relocalization")

    def test_invalid_mutations(self):
        for mutation in ("promotion","duplicate","unknown_evidence","unsupported_bundle","inventoried_track"):
            r = copy.deepcopy(self.reg)
            s = r["datasets"][0]["sequences"][0]
            if mutation=="promotion": r["policy"]["automatic_promotion"]=True
            elif mutation=="duplicate": r["datasets"][0]["sequences"].append(s)
            elif mutation=="unknown_evidence": s["evidence"].append("not_existing")
            elif mutation=="unsupported_bundle": r["datasets"][3]["sequences"][0]["bundle_route"]="v2_data_legacy"
            else: s["stage"]="inventoried"
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                validate(r,self.legacy)

    def test_document_reproducible(self):
        self.assertEqual(DOCUMENT.read_text(encoding="utf-8"),markdown(self.reg))

if __name__ == "__main__":
    unittest.main()
