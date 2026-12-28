import unittest,tempfile
from pathlib import Path
from e06_b2e3b_score import strata
from e06_b2e3b_native import admit

class NativeTest(unittest.TestCase):
    def test_bins(self):
        stamps=list(range(6));support=dict(zip(stamps,[0,.25,.50,.75,1,None]))
        e={0:dict(xyz_m=.5,xy_m=.5,z_m=0.,angle_deg=0.,**{'class':'danger'}),1:dict(xyz_m=.1,xy_m=.1,z_m=0.,angle_deg=0.,**{'class':'correct'})}
        b=strata(e,stamps,support)
        self.assertEqual(b['0.00-0.25']['danger'],1);self.assertEqual(b['0.25-0.50']['correct'],1)
        self.assertEqual(b['0.75-1.00']['missing'],2);self.assertEqual(b['unavailable']['missing'],1)
    def test_unlocked(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);(p/'map-profiles.json').write_text('{}')
            with self.assertRaises(AssertionError):admit(p,'FULL')
if __name__=='__main__':unittest.main()
