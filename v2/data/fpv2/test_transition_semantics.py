import tempfile,unittest
from pathlib import Path
from transition_semantics import selected_locks,ref_report,validate,REQ
from reference_audit import read
class TransitionTest(unittest.TestCase):
    def test_request(self):
        r=read(REQ);validate(r);r['promotion']=True
        with self.assertRaises(ValueError):validate(r)
    def test_distinct_sequence_count(self):
        b={'topics':[dict(topic='/x',type='type',message_md5='a',count=19)]}
        old={'topics':[dict(topic='/x',type='type',md5='a',count=1)]}
        self.assertEqual(selected_locks(b,old)[0]['count'],19)
        b['topics'][0]['message_md5']='b'
        with self.assertRaises(ValueError):selected_locks(b,old)
    def test_reference_semantics_not_assumed(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'ref.txt';p.write_text('1.1 0 0 0 0 0 0 1\n1.2 1 1 1 0 0 0 1\n')
            r=ref_report(p,[(1100000000,[],[]),(1200000000,[],[])],{'imu':[1000000000,2000000000]})
            self.assertEqual(r['rows'],2)
            self.assertEqual(r['distinct_quaternion_rows'],1)
            self.assertIn('unqualified',r['format_candidate'])
