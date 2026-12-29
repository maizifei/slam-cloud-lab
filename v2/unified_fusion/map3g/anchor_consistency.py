"""Compare two independently fixed gauges, never fit either to query poses.
Exact measured anchor and its source epoch; each native local capture may
differ numerically. Physical repeatability screen: 1 mm / 0.01 degree.
"""
import csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
POS_M=.001
ROT_DEG=.01
def read(path):return json.loads(Path(path).read_text())
def pose(x):
    T=np.eye(4);T[:3,3]=[float(x[k]) for k in ('tx','ty','tz')]
    T[:3,:3]=Rotation.from_quat([float(x[k]) for k in ('qx','qy','qz','qw')]).as_matrix()
    return T
def one(arm):
    with (arm/'run/map_prior_anchor.csv').open() as f:rows=list(csv.DictReader(f))
    assert [x['event'] for x in rows]==['capture','received','bound']
    assert len({int(x['source_ns']) for x in rows})==1
    C,M,W=map(pose,rows);z=read(arm/'JOINT-report.json')
    assert np.max(abs(W@C-M))<1e-8 and np.max(abs(W-np.array(z['T_map_world'])))<1e-8
    assert np.max(abs(M-np.array(read(arm/'source.json')['source_bootstrap']['T_map_imu_at_bootstrap'])))<1e-8
    return rows,C,M,W
def compare(control,candidate):
    # Exact original stamped anchor CDR must be shared, not reconstructed from
    # a fitted trajectory. The whole input fingerprint is also identical.
    assert read(control/'bag-input.json')==read(candidate/'bag-input.json')
    x,C0,M0,W0=one(control);y,C1,M1,W1=one(candidate)
    assert x[1]['source_ns']==y[1]['source_ns'] and all(x[1][k]==y[1][k] for k in ('tx','ty','tz','qx','qy','qz','qw')) and np.max(abs(M0-M1))<1e-10
    # Derived relation from independent native captures, no estimated alignment.
    residual=float(np.max(abs(W0@C0@np.linalg.inv(C1)-W1)));assert residual<1e-8
    mm=float(np.linalg.norm(W0[:3,3]-W1[:3,3]));deg=float(np.degrees(Rotation.from_matrix(W0[:3,:3].T@W1[:3,:3]).magnitude()))
    old=float(np.max(abs(W0-W1)))
    z=dict(same_measured_anchor_and_source_epoch=True,each_native_binding_exact=True,identical_input_fingerprint=True,
        local_capture_relation_max_abs=residual,old_mixed_matrix_abs_max=old,old_mixed_matrix_gate_pass=old<1e-5,
        translation_delta_m=mm,rotation_delta_deg=deg,capture_position_delta_m=float(np.linalg.norm(C0[:3,3]-C1[:3,3])),
        physical_repeatability_pass=mm<=POS_M and deg<=ROT_DEG,position_limit_m=POS_M,rotation_limit_deg=ROT_DEG,
        independent_fixed_map_gauges=True,query_alignment=False,not_accuracy=True)
    assert z['physical_repeatability_pass'],z
    return z
if __name__=='__main__':
    import sys
    print(json.dumps(compare(*map(Path,sys.argv[1:])),indent=2))
