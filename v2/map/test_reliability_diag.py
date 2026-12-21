import copy,unittest
import numpy as np
from reliability_diag import state_checks,plane_mask
class ReliabilityContracts(unittest.TestCase):
    def setUp(self):
        self.track={100+i:[i*.01,0,0,0,0,0,1] for i in range(59)}
        self.gate=dict(overlap_min=.45,rmse_max_m=.30,correction_max_m=2,correction_max_deg=15,plane_count_min=100,plane_ratio_min=.001)
        self.rows=[]
        for t,local in self.track.items():
            row=dict(stamp_ns=str(t),accepted='1',observation_valid='1',candidate_valid='1',pre_geometry_accept='1',reason='accepted',plane_count='200',plane_ratio='.01',overlap='.9',rmse_m='.1',shift_m='.01',angle_deg='.1',points='300',registration_points='300',fit_ms='100')
            for prefix,pose in [('',local),('state_',local),('map_odom_',[0,0,0,0,0,0,1])]:
                row.update({prefix+k:str(v) for k,v in zip(('x','y','z','qx','qy','qz','qw'),pose)})
            self.rows.append(row)
    def test_clean(self):state_checks(self.rows,self.track,self.gate,set())
    def test_geometry_gate_must_block(self):
        rows=copy.deepcopy(self.rows);rows[10]['plane_count']='99'
        with self.assertRaises(ValueError):state_checks(rows,self.track,self.gate,set())
        rows[10].update(accepted='0',observation_valid='0',reason='low_plane_count')
        state_checks(rows,self.track,self.gate,set())
    def test_rejected_transform_must_not_move(self):
        rows=copy.deepcopy(self.rows);r=rows[10]
        r.update(accepted='0',observation_valid='0',pre_geometry_accept='0',reason='low_overlap',map_odom_x='1',state_x='1.1')
        with self.assertRaises(ValueError):state_checks(rows,self.track,self.gate,set())
    def test_missing(self):
        rows=copy.deepcopy(self.rows);r=rows[10]
        r.update(accepted='0',observation_valid='0',pre_geometry_accept='0',candidate_valid='0',reason='forced_missing',plane_count='0',plane_ratio='0',points='0',registration_points='0',fit_ms='0')
        state_checks(rows,self.track,self.gate,{10})
        r['points']='1'
        with self.assertRaises(ValueError):state_checks(rows,self.track,self.gate,{10})
    def test_planar_mask(self):
        x=np.array([[i*.25,j*.25,0] for i in range(20) for j in range(20)])
        v,r=plane_mask(x,16,dict(rng_seed=42,ransac_trials=32,plane_tolerance_m=.06))
        self.assertGreaterEqual(len(v),100);self.assertLess(r['min_max_ratio'],1e-8)
if __name__=='__main__':unittest.main()
