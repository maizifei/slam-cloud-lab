import unittest
from capability_preview import preview,REQUIREMENTS
def case(flags=None):
    return dict(dataset='d',sequence='s',contract_key='test',capabilities=flags or {})
class Preview(unittest.TestCase):
    def test_fail_closed(self):
        self.assertEqual(preview([case(dict(normalized=True,lio_runtime=True))],'A_lio_gnss_hf')['eligible_count'],0)
    def test_runtime_not_executable(self):
        x=preview([case(dict(normalized=True,lio_runtime=True))],'lio_runtime')
        self.assertEqual(x['eligible_count'],1);self.assertFalse(x['execution_authorized']);self.assertFalse(x['candidates'][0]['executable'])
    def test_profile_gates(self):
        for p,req in REQUIREMENTS.items():
            flags=dict.fromkeys(req,True)
            self.assertEqual(preview([case(flags)],p)['eligible_count'],1)
            for k in req:
                self.assertEqual(preview([case(dict(flags,**{k:False}))],p)['eligible_count'],0)
    def test_duplicate_and_unknown(self):
        with self.assertRaises(ValueError):preview([case(),case()],'lio_runtime')
        with self.assertRaises(ValueError):preview([case()],'unknown')
        with self.assertRaises(ValueError):preview([case({'normalized':'true'})],'lio_runtime')
if __name__=='__main__':unittest.main()
