"""Test actual archived qualification and safe per-case matrix selection."""
import copy
import json
import tempfile
import unittest
from pathlib import Path
from datasets.cli import CATALOG, LEGACY, read
from datasets.dispatch import make_plan, REQUEST
from datasets.preparation_ds7 import verify
from datasets.benchmark import ASSETS


class DispatchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.qualified=verify()
        cls.registry=read(CATALOG)
        cls.legacy=read(LEGACY)
        cls.request=read(REQUEST)

    def plan(self, req, evidence=None):
        return make_plan(req,self.registry,self.legacy,evidence or self.qualified,"a"*64)

    def test_reviewed_request(self):
        p=self.plan(self.request)
        self.assertEqual((p["native_count"],p["geometry_count"]),(1,2))
        self.assertEqual(p["native_matrix"]["include"][0]["sequence"],"06_1128_outdoor_campus")
        self.assertEqual(p["native_matrix"]["include"][0]["adapter"],"runtime_extension")
        self.assertTrue(p["reviewed_scope"])
        self.assertFalse(p["execution_authorized"])
        self.assertFalse(p["generic_execution"])

    def test_all_five_native_four_geometry(self):
        cases=[]
        for row in self.qualified["native"]:
            cases.append(dict(operation="frozen_native_replay",track="lio_gnss_hf",
                              dataset=row["dataset"],sequence=row["sequence"],profile=row["profile"]))
        for (d,s),(track,mode,m) in ASSETS.items():
            cases.append(dict(operation="geometry_smoke",dataset=d,sequence=s,track=track,map_session=m))
        p=self.plan(dict(self.request,cases=cases))
        self.assertEqual((p["native_count"],p["geometry_count"]),(5,4))
        self.assertEqual({r["adapter"] for r in p["native_matrix"]["include"]},{"runtime_native","runtime_extension"})

    def test_duplicate_alias_rejected(self):
        req=copy.deepcopy(self.request)
        dup=dict(req["cases"][0],sequence="06_1128_outdoor_campus")
        req["cases"].append(dup)
        with self.assertRaisesRegex(ValueError,"duplicate canonical"):
            self.plan(req)

    def test_candidate_cannot_dispatch(self):
        req=dict(self.request,cases=[dict(operation="frozen_native_replay",dataset="fpv2",sequence="ugv_transition00",
                                         track="lio_gnss_hf",profile="lio-gnss-hf-legacy-c00")])
        with self.assertRaises(ValueError): self.plan(req)

    def test_i2nav_prepared_not_qualified(self):
        req=dict(self.request,cases=[dict(operation="frozen_native_replay",dataset="i2nav-robot",sequence="building00",
                                         track="lio_gnss_hf",profile="lio-gnss-hf-legacy-c00")])
        with self.assertRaises(ValueError):self.plan(req)

    def test_wrong_map_profile_and_operation(self):
        for idx,field,value in ((0,"profile","unreviewed"),(1,"map_session","other"),(0,"operation","arbitrary")):
            r=copy.deepcopy(self.request);r["cases"][idx][field]=value
            with self.assertRaises(ValueError):self.plan(r)

    def test_extra_options_and_promotion_rejected(self):
        r=copy.deepcopy(self.request);r["cases"][0]["shell"]="echo test"
        with self.assertRaises(ValueError):self.plan(r)
        e=copy.deepcopy(self.qualified);e["native"][0]["runtime_admission"]=True
        case=e["native"][0];r=dict(self.request,cases=[dict(operation="frozen_native_replay",dataset=case["dataset"],
          sequence=case["sequence"],track="lio_gnss_hf",profile=case["profile"])])
        with self.assertRaises(ValueError):self.plan(r,e)

    def test_empty_submatrix(self):
        p=self.plan(dict(self.request,cases=[self.request["cases"][1]]))
        self.assertEqual(p["native_matrix"],{"include":[]})
        self.assertEqual(p["native_count"],0)


if __name__=="__main__":unittest.main()
