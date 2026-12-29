"""Sparse official scoring and unaligned fixed-map trajectory comparison for light-map tests."""
import csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2f'))
import joint_score as s
p=s.p;c=s.c;read=s.read
def metric(v):
    v=np.asarray(v,float)
    return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.quantile(v,.95)),max=float(v.max())) if len(v) else None
def pose_row(r):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat([float(r[k]) for k in ('qx','qy','qz','qw')]).as_matrix();T[:3,3]=[float(r[k]) for k in ('tx','ty','tz')]
    return c.se3(T)
def mapped(raw,T):
    t,v=raw;x=(v[:,:3]+Rotation.from_quat(v[:,3:]).apply(c.BASE))@T[:3,:3].T+T[:3,3]
    r=Rotation.from_matrix(T[:3,:3])*Rotation.from_quat(v[:,3:]);return t,x,r
def run(arm,baseline,restore,official,out):
    out.mkdir(parents=True,exist_ok=True)
    s.run(arm,restore,official,out/'sparse-score.json')
    score=read(out/'sparse-score.json');jr=read(arm/'JOINT-report.json');mask=jr['availability']
    assert jr['map_unavailable_experiment'] and jr['unavailable_scan_emissions']==0 and jr['actual_graph_factors']['GNSS_fixed']>=.98*1117
    # Archived unmasked original output location, with actual in-run binding.
    d=baseline/'prepared/live/run';raw0=p.load_tape(d/'hf_local.tum');raw1=p.load_tape(arm/'run/hf_local.tum')
    with (d/'map_prior_anchor.csv').open() as ff:rows=list(csv.DictReader(ff))
    assert [r['event'] for r in rows]==['capture','received','bound'];C,O,W=map(pose_row,rows);assert np.max(abs(W@C-O))<1e-8
    W1=c.se3(jr['T_map_world']);t0,x0,R0=mapped(raw0,W);t1,x1,R1=mapped(raw1,W1)
    common,i,j=np.intersect1d(t0,t1,return_indices=True);assert len(common)>.95*min(len(t0),len(t1))
    z=np.linalg.norm(x0[i]-x1[j],axis=1);dr=np.degrees((R0[i].inv()*R1[j]).magnitude())
    all_mask=np.zeros(len(common),bool);case=[]
    steps=np.linalg.norm(np.diff(raw1[1][:,:3],axis=0),axis=1);ts=t1[1:]
    for lo,hi in mask['unavailable_windows_ns']:
        m=(common>=lo)&(common<hi);a=(common>=hi)&(common<hi+5_000_000_000);all_mask|=m
        case.append(dict(window_ns=[lo,hi],during_position_difference_m=metric(z[m]),during_rotation_difference_deg=metric(dr[m]),
            first_5s_after_position_difference_m=metric(z[a]),first_5s_after_rotation_difference_deg=metric(dr[a]),
            during_raw_step_m=metric(steps[(ts>=lo)&(ts<hi)]),first_5s_after_raw_step_m=metric(steps[(ts>=hi)&(ts<hi+5_000_000_000)])))
    # Already independently evaluated locally, score only at the same 16 control IDs.
    base=read(H/'LOCAL_REVIEW.json')['joint_scores']['K12-MS-guard']
    assert [x['id'] for x in base['controls']]==[x['id'] for x in score['controls']]
    delta={k:{m:score['groups'][k][m]-base['groups'][k][m] for m in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')} for k in score['groups']}
    res=dict(stage='Map-3-B2',case=jr['availability_case'],evaluation_integrity_pass=True,source_mask=mask,available_graph_coverage=jr['available_graph_coverage'],
        map_factors=jr['actual_graph_factors']['MapAbsolute'],gnss_factors=jr['actual_graph_factors']['GNSS_fixed'],sparse_groups=score['groups'],
        unmasked_guard_sparse_groups=base['groups'],mask_minus_unmasked_sparse_m=delta,common_raw_epochs=len(common),common_fraction=len(common)/min(len(t0),len(t1)),
        whole_fixed_map_position_difference_m=metric(z),whole_fixed_map_rotation_difference_deg=metric(dr),unavailable_windows=case,
        continuous_truth=False,continuous_difference_not_error=True,query_pose_fit=False,formal_accuracy_admission=False,promotion=False)
    c.receipt.write(out/'report.json',res);print(json.dumps(res,indent=2),flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
