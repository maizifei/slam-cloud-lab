import tempfile, unittest
from pathlib import Path
from split_diag import check_match,resolve,read,REQ
class SplitTests(unittest.TestCase):
    def test_request(self):
        r=read(REQ);self.assertEqual(resolve(r)['experiment_id'],'V2-P1-07-A2-A')
        r['promotion']=True
        with self.assertRaises(ValueError):resolve(r)
    def test_rejected_pose_hold(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'obs.csv'
            p.write_text('stamp_ns,accepted,reason,overlap,rmse_m,shift_m,angle_deg,map_odom_x,map_odom_y,map_odom_z,map_odom_qx,map_odom_qy,map_odom_qz,map_odom_qw\n1,1,accepted,.8,.1,.2,1,0,0,0,0,0,0,1\n2,0,low_overlap,.1,-1,0,0,0,0,0,0,0,0,1\n')
            self.assertEqual(check_match(p,[1,2],False)['accepted'],1)
            p.write_text(p.read_text().replace('low_overlap,.1,-1,0,0,0,0,0,0,0,0,1','low_overlap,.1,-1,0,0,1,0,0,0,0,0,1'))
            with self.assertRaises(ValueError):check_match(p,[1,2],False)
