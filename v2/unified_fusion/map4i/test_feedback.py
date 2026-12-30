import tempfile,time,unittest
from pathlib import Path
import numpy as np
from feedback import Feedback
I=np.eye(4)
def P(x):
    t=I.copy();t[0,3]=x;return t
class Test(unittest.TestCase):
    def fixture(self,mode,d):
        f=Feedback(d,1_000_000_000,P(20),mode)
        (d/'map_prior_anchor.csv').write_text('event,source_ns,state_s,lo_s,hi_s,tx,ty,tz,qx,qy,qz,qw\ncapture,1000000000,1,0,1,0,0,0,0,0,0,1\nreceived,1000000000,1.1,0,1,10,0,0,0,0,0,1\nbound,1000000000,1.1,0,1,10,0,0,0,0,0,1\n')
        (d/'map_prior_decisions.csv').write_text('epoch,process_state,witness,event,zx,zy,zz,sigma_rot,sigma_pos\n')
        (d/'hf_local.tum').write_text('1.150000000 5 0 0 0 0 0 1\n1.300000000 500 0 0 0 0 0 1\npartial')
        for i in range(5):f.onlio(1_000_000_000+50_000_000*i,P(i*.5),time.monotonic_ns())
        return f
    def test_hf_past_only_and_partial(self):
        with tempfile.TemporaryDirectory() as x:
            f=self.fixture('hf-always',Path(x));T,m=f.select(1_200_000_000,P(2),time.monotonic_ns());self.assertEqual(m['seed_kind'],'hf_causal')
            self.assertAlmostEqual(T[0,3],15.5);self.assertEqual(m['hf_epoch_ns'],1_150_000_000)
    def test_ack_only_and_loss(self):
        with tempfile.TemporaryDirectory() as x:
            d=Path(x);f=self.fixture('ack-then-hf',d);f.publish(1_100_000_000,P(30),P(1),time.monotonic_ns())
            with (d/'map_prior_decisions.csv').open('a') as o:o.write('1.1,1.12,1.1,submit,0,0,0,0.2,0.5\n')
            T,m=f.select(1_200_000_000,P(2),time.monotonic_ns());self.assertEqual(m['seed_kind'],'ack_causal');self.assertAlmostEqual(T[0,3],31)
            T,m=f.select(5_000_000_000,P(5),time.monotonic_ns());self.assertEqual(m['seed_kind'],'ack_causal');self.assertEqual(m['fallback_reason'],'hf_stale')
    def test_rejected_not_seeded(self):
        with tempfile.TemporaryDirectory() as x:
            d=Path(x);f=self.fixture('ack-then-hf',d);f.publish(1_100_000_000,P(999),P(1),time.monotonic_ns())
            with (d/'map_prior_decisions.csv').open('a') as o:o.write('1.1,1.12,1.1,innovation,0,0,0,0.2,0.5\n')
            T,m=f.select(1_200_000_000,P(2),time.monotonic_ns());self.assertEqual(m['seed_kind'],'hf_causal');self.assertAlmostEqual(T[0,3],15.5)
if __name__=='__main__':unittest.main()
