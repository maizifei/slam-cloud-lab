"""Small deterministic seed and evaluator contract tests (no ROS or dataset)."""
import csv,json,os,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2e2a_seed import apply_pose,maybe_seed
from e06_b2e2b_gap import PROFILES,E2C_PROFILES,Gap,bounds,omitted
from e06_b2e2b_score import stable,pose_close,main
from e06_b2d2c_audit import sha

def dump(p,x):p.write_text(json.dumps(x)+'\n')
def table(p,columns,rr):
    with p.open('w') as f:
        w=csv.writer(f);w.writerow(columns);w.writerows(rr)
class SeedTest(unittest.TestCase):
    def test_transform(self):
        p=[1,2,3,*Rotation.from_euler('xy',[13,24],degrees=True).as_quat()]
        self.assertEqual(apply_pose(p,'EXACT'),p)
        self.assertEqual(apply_pose(p,'TX20')[:3],[3,2,3])
        self.assertTrue(np.allclose(apply_pose(p,'YAW30')[:3],p[:3]))
        q=Rotation.from_quat(apply_pose(p,'YAW30')[3:])
        self.assertLess((q*(Rotation.from_euler('z',30,degrees=True)*Rotation.from_quat(p[3:])).inv()).magnitude(),1e-10)
    def test_capture(self):
        ts=[100_000_000*i for i in range(1,9)]
        v={t:{'class':'correct'} for t in ts};v[ts[1]]={'class':'danger'}
        self.assertEqual(stable(v,ts,0)['first_stable_confirmation_s'],.7)
        self.assertFalse(stable({},ts,0)['captured'])
    def test_s1_full_fixture(self):
        self.fixture("E06-B2-E2-B",PROFILES,"GAP2","GAP10")
    def test_multi_onset(self):
        self.fixture("E06-B2-E2-C",E2C_PROFILES,"T10_GAP2","T30_GAP10")
    def fixture(self,stage,profiles,gap2,missing):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);ev=root/'ev';ev.mkdir()
            seed=1000000000;epochs=[seed+i*100_000_000 for i in range(433)]
            s=dict(dataset='D04',frame='map',base_frame='livox_frame',stamp_ns=seed,bag_ns=seed,pose_xyzw=[0,0,0,0,0,0,1])
            source=root/'seed.json';dump(source,s)
            table(ev/'reference.csv',['stamp_ns','x','y','z','qx','qy','qz','qw'],[[t,0,0,0,0,0,0,1] for t in epochs])
            table(ev/'clouds.csv',['stamp_ns','bag_ns'],[[t,t] for t in epochs])
            m=dict(dataset='D04',reference_sha256=sha(ev/'reference.csv'),clouds_sha256=sha(ev/'clouds.csv'),reference_rows=433,seed_sha256=sha(source),map_sha256='map',counts={'/livox/imu':44})
            dump(ev/'manifest.json',m)
            for key in profiles:
                p=root/key;p.mkdir()
                with patch.dict(os.environ,E06_SEED_PROFILE='EXACT',E06_SCAN_GAP_PROFILE=key,E06_SCAN_GAP_STAGE=stage):
                    new,z=maybe_seed(s,source,p)
                    gap=Gap('D04',seed,p)
                    kept=[t for t in epochs if not gap.observe(True,t,t,str(t).encode())]
                    for i in range(44):gap.observe(False,seed+i,seed+i,b'imu')
                    g=gap.finish()
                table(p/'cloud-sends.csv',['stamp_ns','bag_ns','sent_mono_ns','seed_admitted'],[[t,t,t,1] for t in kept])
                (p/'params.yaml').write_text('fixed');(p/'tf-plan.jsonl').write_text('fixed')
                rr=[dict(stamp_ns=seed,seed_ack_phase=True,frame='map',pose=new['pose_xyzw'],recv_mono_ns=seed)]
                # A deliberately absent-output case must contribute 432 missing epochs.
                if key!=missing:
                    rr += [dict(stamp_ns=t,seed_ack_phase=False,frame='map',pose=s['pose_xyzw'],recv_mono_ns=t+5000000) for t in kept[1:]]
                (p/'poses.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in rr))
                r=dict(dataset='D04',seed_sha256=sha(source),manifest_sha256=sha(ev/'manifest.json'),map_sha256='map',seed_stamp_ns=seed,seed_intervention=z,
                    reference_runtime_access=False,formal_accuracy=False,promotion=False,map_unchanged=True,method='NDT_OMP',external_odom=True,seed_sent=1,seed_ack=True,seed_anchor_tf=True,
                    sent_imu=44,sent_clouds=len(kept),scan_gap=g,tf_emitted=433,odom_expected=433,odom_available=433,binary_sha256='bin',lio_receipt_sha256='lr',lio_pose_sha256='lp',complete=True)
                dump(p/'receipt.json',r)
            main('S1',ev,root,root/'score',stage=stage)
            x=json.loads((root/'score/result.json').read_text())
            self.assertEqual(x['results'][missing]['metrics']['missing'],432)
            self.assertEqual(x['results']['CONTROL']['metrics']['correct'],432)
            self.assertEqual(x['control_common'][missing]['common'],0)
            self.assertEqual(x['results'][gap2]['recovery']['first_stable_confirmation_s'],.4)
            self.assertEqual(x['results'][gap2]['planned_gap']['missing'],20)
            self.assertEqual(x['results'][gap2]['retained_metrics']['missing'],0)
            self.assertFalse(x['results'][missing]['recovery']['captured'])
            self.assertTrue(x['results'][gap2]['recovery']['pre_gap_stable_last_5s'])
            self.assertTrue(x['results'][gap2]['recovery']['last_pre_gap_reference_correct'])
            self.assertEqual(x['results'][gap2]['planned_gap']['expected'],20)
            self.assertEqual(x['results'][gap2]['retained_metrics']['expected'],412)
            self.assertEqual(x['results'][gap2]['pre_gap']['expected'],199 if stage.endswith('-B') else 99)
            self.assertEqual(x['results'][gap2]['post_first_5s']['expected'],50)
            self.assertEqual(x['control_common'][gap2]['control_first_5s']['expected'],50)
            self.assertEqual(x['results']['CONTROL']['planned_gap']['expected'],0)
            self.assertEqual(x['results']['CONTROL']['retained_metrics']['expected'],432)
if __name__=='__main__':unittest.main()
