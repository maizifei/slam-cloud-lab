import copy
import unittest
from datasets.cli import ROOT,CATALOG,LEGACY,read
from datasets.route import prepare_plan
from datasets.source_probe import metadata_check

class DataPlaneBridgeTests(unittest.TestCase):
    def test_legacy_plan_all_six_routes(self):
        req=read(ROOT/"datasets/requests/DS-2-B-legacy-plan.json")
        plan=prepare_plan(req,read(CATALOG),read(LEGACY))
        self.assertEqual(len(plan["legacy_plan"]["cases"]),6)
        self.assertFalse(plan["execution_authorized"])
        self.assertFalse(plan["legacy_plan"]["algorithm_build"])
        self.assertEqual(plan["legacy_plan"]["cases"][3]["sequence"],"06_1128_outdoor_campus")
        self.assertTrue(all(len(x["key"])==64 for x in plan["legacy_plan"]["cases"]))
        # Same request identity must preserve stable legacy contract keys.
        second=prepare_plan(req,read(CATALOG),read(LEGACY))
        self.assertEqual(second,plan)

    def test_plan_reject_nonadmitted(self):
        for cases in [
            [{"dataset":"fpv2","sequence":"ugv_transition00","mode":"cold"}],
            [{"dataset":"rtk-slam","sequence":"construction_seq2","mode":"recover"}],
            [{"dataset":"msn-de","sequence":"campus_06","mode":"cold"},{"dataset":"msn-de","sequence":"06_1128_outdoor_campus","mode":"cold"}],
        ]:
            with self.subTest(cases=cases),self.assertRaises(ValueError):
                prepare_plan({"experiment_id":"DS-test","cases":cases},read(CATALOG),read(LEGACY))

    def test_provider_metadata_not_payload(self):
        expected=[{"path":"a","bytes":3,"md5":"a"*32,"sha256":"b"*64}]
        rows=[{"path":"a","bytes":3,"md5":"a"*32,"sha256":None}]
        self.assertEqual(metadata_check(expected,rows)[0]["provider_hashes_verified"],["md5"])
        for change in [{"bytes":4},{"md5":"c"*32},{"md5":None},{"sha256":"c"*64}]:
            with self.subTest(change=change),self.assertRaises(ValueError):
                metadata_check(expected,[rows[0]|change])
        with self.assertRaises(ValueError):metadata_check(expected,[])
        with self.assertRaises(ValueError):metadata_check(expected,rows+rows)
if __name__=="__main__":unittest.main()
