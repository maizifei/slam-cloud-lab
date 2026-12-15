"""Segment-wise natural GNSS outage report. No tuning or whole-trajectory alignment.
Pure-LIO displacement is rotated once using HF and raw LIO attitude at each gap
entry; this is a locally anchored relative comparator, not standalone absolute ATE.
"""
import csv,json,pathlib,sys
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
B=pathlib.Path(sys.argv[1]);R=B/'R0';E=pathlib.Path(sys.argv[2]);O=pathlib.Path(sys.argv[3]);O.mkdir(parents=True,exist_ok=True)
A=json.loads((B/'input_audit.json').read_text())
C=json.loads((E/'evaluation.json').read_text())
ref=next(x for x in C['candidate_ranking'] if x['axis']=='ENU' and x['point']=='antenna')
top=C['candidate_ranking'][0]
H=np.loadtxt(R/'traj_online.txt');L=np.loadtxt(R/'lio_local.tum')
G=np.loadtxt(E/'groundtruth_utc_raw.tum');G[:,1:4]+=np.array(ref['shift'])
F=np.loadtxt(E/'rtk_enu.csv',delimiter=',',skiprows=1)
# Same physical point: IMU local pose for L, base-centre position and IMU quaternion for H.
ant=np.array(A['antenna_in_imu']);base=np.array(A['base_in_imu'])
hq=Slerp(H[:,0],Rotation.from_quat(H[:,4:8]));lq=Slerp(L[:,0],Rotation.from_quat(L[:,4:8]))
H[:,1:4]+=Rotation.from_quat(H[:,4:8]).apply(ant-base)
L[:,1:4]+=Rotation.from_quat(L[:,4:8]).apply(ant)
M=json.loads((B/'rtk_matches.json').read_text())
accepted=sorted({x['rtk_utc'] for x in M if 0<=x['dt']<=.25 and x['q']==1 and x['cov_valid']})
submitted=[]
with open(R/'events.csv') as f:
    for row in csv.DictReader(f):
        if row['event']=='gnss_submitted':submitted.append(float(row['timestamp']))
submitted=np.array(sorted(set(submitted)))
hd=np.genfromtxt(R/'hold_decisions.csv',delimiter=',',names=True)
hd=np.atleast_1d(hd)
start=A['bag_start_utc'];end=A['bag_end_utc']
lock=float((R/'heading_alignment.txt').read_text().split()[0])
fq=F[(F[:,0]>=start)&(F[:,0]<=end)]
sf=fq[fq[:,4]==1,0]
lo=max(H[0,0],L[0,0],G[0,0]);hi=min(H[-1,0],L[-1,0],G[-1,0])
def interp(a,t):
    return np.stack([np.interp(t,a[:,0],a[:,j]) for j in range(1,4)],axis=1)
def metric(e):
    if not len(e):return {'n':0}
    n=np.linalg.norm(e,axis=1)
    return dict(n=len(e),rmse_3d=float(np.sqrt(np.mean(n*n))),rmse_xy=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),rmse_z=float(np.sqrt(np.mean(e[:,2]**2))),max_3d=float(n.max()))
def intervals(ts,minimum=5):
    return [(float(a),float(b)) for a,b in zip(ts,ts[1:]) if b-a>=minimum]
def inspect(a,b):
    rec=dict(last_eligible_utc=a,next_eligible_utc=b,last_eligible_from_bag_start_s=a-start,interfix_s=b-a,missing_nominal_epochs=max(0,b-a-1),
      source_q1_between=int(np.sum((sf>a)&(sf<b))),source_nonfixed_between=int(np.sum((fq[:,0]>a)&(fq[:,0]<b)&(fq[:,4]!=1))),
      source_no_solution_epoch_estimate=max(0,int(round(b-a))-1-int(np.sum((fq[:,0]>a)&(fq[:,0]<b)))),
      submitted_between=int(np.sum((submitted>a)&(submitted<b))),post_lock=bool(a>=lock),scored=False)
    if a<lo or b>hi:
        rec['unscored_reason']='outside common online LIO/HF/reference interval';return rec
    hs=hd[(hd['timestamp']>=a)&(hd['timestamp']<=b+10)]
    active=hs[hs['hold']==1]
    if len(active):
        rec['hold_entry_from_last_eligible_s']=float(active['timestamp'][0]-a)
        within=hs[(hs['timestamp']>=active['timestamp'][0])&(hs['hold']==0)]
        rec['hold_exit_from_next_eligible_s']=float(within['timestamp'][0]-b) if len(within) else None
    gt_window=G[(G[:,0]>=a-1)&(G[:,0]<=b+1),0]
    if len(gt_window)<2 or np.max(np.diff(gt_window))>2 or gt_window[0]>a or gt_window[-1]<b:
        rec['unscored_reason']='reference coverage or cadence gap';return rec
    # Pre-return sample at scheduled 1 Hz before the next eligible fix, not after correction.
    t=np.array(sorted(set([a,b-1,b]+[float(v) for v in G[:,0] if a<v<b-1])))
    if len(t)<3 or t[1]<a:return rec
    x=interp(H,t);g=interp(G,t);l=interp(L,t);err=x-g
    align=(hq(a)*lq(a).inv()).as_matrix()
    lrel=(l-l[0])@align.T-(g-g[0])
    hrel=(x-x[0])-(g-g[0])
    k=int(np.argmin(abs(t-(b-1))))
    rec.update(scored=True,absolute_during=metric(err[:-1]),hf_relative_during=metric(hrel[:-1]),lio_entry_attitude_aligned_relative_during=metric(lrel[:-1]),
      hf_pre_return_relative_error_xyz=hrel[k].tolist(),hf_pre_return_relative_error_3d=float(np.linalg.norm(hrel[k])),
      lio_pre_return_relative_error_xyz=lrel[k].tolist(),lio_pre_return_relative_error_3d=float(np.linalg.norm(lrel[k])),
      hf_pre_return_absolute_error_xyz=err[k].tolist(),hf_first_return_absolute_error_xyz=err[-1].tolist())
    post=G[(G[:,0]>=b)&(G[:,0]<=min(b+10,hi)),0]
    rec['hf_post_return_10s']=metric(interp(H,post)-interp(G,post))
    return rec
out=[inspect(a,b) for a,b in intervals(accepted)]
summary=dict(reference_assumption='ENU antenna hypothesis, RTK-derived translation; not independent certified truth',
    reference_candidate_supported=bool(top['axis']=='ENU' and top['point']=='antenna'),
    reference_rtk_holdout_rmse_m=ref['holdout']['rmse_3d'],
    heading_lock_after_start_s=lock-start,exact_bag_duration_s=end-start,
    input_eligible_count=len(accepted),actual_submitted_count=len(submitted),
    source_fixed_gaps=[dict(start=a,end=b,interfix_s=b-a) for a,b in intervals(sf)],
    usable_input_gaps=out,scored_natural_gap_ge10_count=sum(r['scored'] and r['interfix_s']>=10 and r['source_q1_between']==0 for r in out),
    lio_comparator='Relative displacement aligned by entry HF-vs-LIO attitude only; no truth alignment',
    limitation='Published RTKLIB solution processing causality and GNSS/INS reference independence unverified. Initial or terminal outages without two bounding Fixed epochs are not scored here.')
(O/'outage_metrics.json').write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
