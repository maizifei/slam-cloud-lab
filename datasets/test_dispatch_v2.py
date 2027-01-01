import copy, unittest
from datasets.cli import CATALOG,LEGACY,read
from datasets.dispatch_v2 import make_plan,REQUEST
from datasets.preparation_ds8 import verify

class DS9Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.e=verify();cls.req=read(REQUEST);cls.reg=read(CATALOG);cls.legacy=read(LEGACY)
    def plan(self,req,e=None):
        return make_plan(req,self.reg,self.legacy,e or self.e,"a"*64)
    def test_actual_evidence(self):
        self.assertEqual((self.e["passed_jobs"],len(self.e["native"]),len(self.e["geometry"])),(9,6,4))
    def test_two_matrices(self):
        p=self.plan(self.req);self.assertEqual((p["native_count"],p["i2nav_count"],p["geometry_count"]),(1,1,0));self.assertFalse(p["promotion"])
    def test_i2nav_not_native(self):
        x=copy.deepcopy(self.req);x["cases"][1]["operation"]="frozen_native_replay"
        with self.assertRaises(ValueError):self.plan(x)
    def test_i2nav_duplicate(self):
        x=copy.deepcopy(self.req);x["cases"].append(x["cases"][1])
        with self.assertRaises(ValueError):self.plan(x)
    def test_profile(self):
        x=copy.deepcopy(self.req);x["cases"][1]["profile"]="historical-b2"
        with self.assertRaises(ValueError):self.plan(x)
    def test_no_admission(self):
        e=copy.deepcopy(self.e);e["native"][-1]["runtime_admission"]=True
        with self.assertRaises(ValueError):self.plan(self.req,e)
    def test_i2nav_only(self):
        p=self.plan(dict(self.req,cases=[self.req["cases"][1]]));self.assertEqual((p["native_count"],p["i2nav_count"]),(0,1))
if __name__=="__main__":unittest.main()
