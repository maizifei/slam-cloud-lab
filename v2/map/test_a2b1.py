import tempfile,unittest
from pathlib import Path
import a2b1 as b
class B1Tests(unittest.TestCase):
    def test_request(self):
        p=b.read(b.REQ);self.assertEqual(b.resolve(p)['experiment_id'],'V2-P1-07-A2-B1')
        p['promotion']=True
        with self.assertRaises(ValueError):b.resolve(p)
    def test_stats(self):
        self.assertEqual(b.stats([.1,.3,.5])['median'],.3)
        with self.assertRaises(ValueError):b.stats([float('nan')])
