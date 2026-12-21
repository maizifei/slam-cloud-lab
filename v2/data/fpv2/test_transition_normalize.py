import json,tempfile,unittest,zipfile
from pathlib import Path
from transition_normalize import validate,prior,REQ,read
class TransitionNormalizeTests(unittest.TestCase):
    def test_request_scope(self):
        r=read(REQ);validate(r);r['promotion']=True
        with self.assertRaises(ValueError):validate(r)
    def test_prior_gate(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'prior.zip'
            with zipfile.ZipFile(p,'w') as z:
                for n,v in [('qualification',dict(experiment_id='V2-P1-06-C4-A',audit_complete=False,payload_decode_pass=True,wire_schema_matches_parking=True,promotion=False)),('source-receipt',{}),('bag_audit',{}),('calibration',{})]:z.writestr(n+'.json',json.dumps(v))
            with zipfile.ZipFile(p) as z:
                with self.assertRaises(ValueError):prior(z,read(REQ))
