"""Reference is only mounted in this job. Native TF scored without global alignment."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from prepare import read
from e06_tape import sha
from e06_b2a_score import interp,metrics
def main(native,ev,pair,out):
    a=read(native/'receipt.json');m=read(ev/'manifest.json');b=read(pair/'receipt.json')
    assert a['manifest_sha256']==b['manifest_sha256']==sha(ev/'manifest.json')
    assert a['dataset']==m['dataset']==b['dataset']
    assert sha(ev/'reference.csv')==m['reference_sha256']
    transport=a['complete'] and a['tiles_unchanged'] and a['stream_sha256']==b['stream_sha256'] and a['counts']==b['counts']==a['expected_counts']
    rows={}
    for line in (native/'tf.jsonl').read_text().splitlines():
        r=json.loads(line)
        if r['pose'] is not None and r['frame']=='map' and r['child']=='base_link' and r['stamp_ns']>0:
            rows.setdefault(r['stamp_ns'],r)
    series=(np.array(sorted(rows),dtype=np.int64),rows,None)
    refs={}
    with (ev/'reference.csv').open() as f:
        for r in csv.DictReader(f):
            t=int(r['stamp_ns'])
            if t>=a['seed_stamp_ns']:refs[t]=np.array([float(r[k]) for k in ['x','y','z','qx','qy','qz','qw']])
    def score(t_il):
        ext=np.r_[t_il,np.eye(3).ravel()];err=[]
        for t,g in refs.items():
            q=interp(t,series,ext)
            if q is None:continue
            p,r,recv,_=q
            err.append([np.linalg.norm(p-g[:3]),np.degrees((Rotation.from_quat(g[3:]).inv()*r).magnitude()),(recv-a['schedule_mono_ns']-(t-a['first_bag_ns']))/1e6])
        return metrics(err,len(refs))
    result=dict(stage='E06-B2-B-S2-score',dataset=m['dataset'],formal_accuracy=False,promotion=False,transport_gate=bool(transport),native_smoke=a.get('smoke_pass',False),valid_tf_unique=len(rows),expected_reference=len(refs),native_scan_pose_interpretation=score([0.,0.,0.]),native_imu_pose_interpretation=score([-.011,-.02329,.04412]),frame_policy='native map->base_link is not yet independently certified as lidar or IMU center; report both, do not choose by error',association='same as B2-A, max 20ms bracket, no extrapolation or post alignment',receipt_sha256=sha(native/'receipt.json'))
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2)+'\n');print(result)
    assert transport
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
