"""Create independent no-initial-pose recovery benchmark inputs from fixed
D04 loss probes. Keep nominal reference evaluator strictly separate; no
world/anchor/causal seed pose and no truth in package. Optionally use
relative LIO between current and previous two native scans."""
import json,sys,shutil
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4q'))
from d04_recovery import load,schedule,pose,read,write,sha,NS
def main(native,path,prior,out):
    arm,old,rr,xyz=load(native,path,prior);ro=schedule(old)
    L={r['stamp_ns']:pose(r['normalized_pose']) for r in read(arm/'lio-roster.json')}
    imu=np.asarray(read(arm/'bag-input.json')['/livox/imu']['header_ns'],np.int64)
    out.mkdir(parents=True,exist_ok=True);shutil.copyfile(path,out/'map.pcd');assert sha(out/'map.pcd')==sha(path)
    Q=[]
    for i,kind in ro:
        t=old[i]['source_ns'];p=rr[i];s=[]
        window=[i-2,i-1,i];lo,hi=np.searchsorted(imu,[old[window[0]]['source_ns'],t])
        multi=bool(max(np.diff(imu[lo:hi+1]),default=NS)<=100_000_000 and all(0<=t-old[j]['source_ns']<=3*NS and rr[j]['release_ns']<=p['release_ns'] and rr[j]['lio_delivery_ns']<=p['release_ns'] for j in window))
        for j in window if multi else [i]:
            x=xyz(old[j],rr[j]);tt=old[j]['source_ns'];label=f"clouds/{tt}.xyz";f=out/label;f.parent.mkdir(exist_ok=True)
            if not f.exists():x.astype('<f4').tofile(f)
            assert sha(f)==rr[j]['scan_sha256']
            T=np.linalg.inv(L[t])@L[tt];assert np.max(abs(T-np.eye(4)))<1e-10 if j==i else np.isfinite(T).all()
            s.append(dict(source_ns=tt,release_ns=rr[j]['release_ns'],cloud=label,sha256=sha(f),point_count=len(x),T_current_imu_from_scan_imu=T.tolist()))
        Q.append(dict(query_id=f'D04-{t}',kind='healthy_control' if kind=='healthy_synthetic' else kind,source_ns=t,
              release_ns=p['release_ns'],single_scan=s[-1]['cloud'],causal_three_scan_available=multi,scans=s))
    assert len(Q)==21 and sum(x['kind']=='natural_loss' for x in Q)==19
    z=dict(stage='Map-4Q-D04-GLoc-handoff',dataset='D04',map_case='normal-priority-52',map_sha256=sha(path),native_roster_sha256=sha(native/'native-body-roster.json'),
           loss_probe_selection='five_consecutive_nonpublications_then_every_30s',query_count=len(Q),no_initial_pose=True,
           map_frame='prior_map_nominal',cloud_frame='native_imu',cloud_format='little_endian_xyz_float32_no_header',only_relative_earlier_LIO=True,
           reference_trajectory_absent=True,absolute_seed_absent=True,formal_accuracy=False,promotion=False,queries=Q)
    write(out/'manifest.json',z)
    # No absolute pose/GT supplied; separate evaluator artifact remains locked
    # by repository. No HF-ready map observation exported.
    print({k:v for k,v in z.items() if k!='queries'})
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
