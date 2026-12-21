import unittest
import transition_full as f
class FullTests(unittest.TestCase):
    def test_request(self):
        r=f.read(f.REQ);f.validate(r)
        r['delivery_counts']['imu']-=1
        with self.assertRaises(ValueError):f.validate(r)
    def test_prior_gate(self):
        import io,zipfile,json
        b=io.BytesIO()
        with zipfile.ZipFile(b,'w') as z:
            for n,v in [('replay/qualification.json',dict(experiment_id='V2-P1-06-C4-B-R',qualification_pass=False)),('replay/resolved-plan.json',{}),('normalization/qualification.json',{}),('normalization/conversion.json',{})]:
                z.writestr(n,json.dumps(v))
        with zipfile.ZipFile(b) as z:
            with self.assertRaises(ValueError):f.previous(f.read(f.REQ),z,z)
