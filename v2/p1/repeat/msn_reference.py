"""Reuse frozen conditional reference conversion. Compare same common reference epochs, no fit to HF."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
root=Path(sys.argv[1])
B=Path('evidence/run13b');E=Path('evidence/run13b2')
read=lambda p:json.loads(p.read_text())
A=read(B/'input_audit.json');C=read(E/'evaluation.json')
ref=next(c for c in C['candidate_ranking'] if c['axis']=='ENU' and c['point']=='antenna')
assert C['candidate_ranking'][0]['axis']=='ENU' and C['candidate_ranking'][0]['point']=='antenna'
G=np.loadtxt(E/'groundtruth_utc_raw.tum');G[:,1:4]+=np.asarray(ref['shift'])
F=np.loadtxt(E/'rtk_enu.csv',delimiter=',',skiprows=1)
lever=np.asarray(A['antenna_in_imu'])-np.asarray(A['base_in_imu'])
H={}
origin=np.asarray(read(root/'r1/enu_origin.json'))
for arm in ('r1','r2','r3'):
    R=root/arm
    assert np.allclose(origin,read(R/'enu_origin.json'),rtol=0,atol=1e-8)
    h=np.loadtxt(R/'traj_online.txt');l=np.loadtxt(R/'lio_local.tum')
    assert all(np.isfinite(x).all() and np.all(np.diff(x[:,0])>0) for x in (h,l))
    s=read(R/'adapter_summary.json');expected=A['written']['/livox/lidar']
    assert s['lio_received']>=.98*expected and s['lio_submitted']>=.97*expected and A['bag_end_utc']-h[-1,0]<2 and A['bag_end_utc']-l[-1,0]<2
    h[:,1:4]+=Rotation.from_quat(h[:,4:8]).apply(lever);H[arm]=h
lo=max([G[0,0]]+[h[0,0] for h in H.values()]);hi=min([G[-1,0]]+[h[-1,0] for h in H.values()])
t=G[(G[:,0]>=lo)&(G[:,0]<=hi),0];q=F[(F[:,4]==1)&(F[:,0]>=lo)&(F[:,0]<=hi),0]
assert len(t)>100 and len(q)>100
def pos(x,t):return np.column_stack([np.interp(t,x[:,0],x[:,j]) for j in range(1,4)])
def metric(e):
    n=np.linalg.norm(e,axis=1)
    return {'n':len(e),'rmse_3d':float(np.sqrt(np.mean(n*n))),'rmse_xy':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'rmse_z':float(np.sqrt(np.mean(e[:,2]**2))),'p95_3d':float(np.percentile(n,95))}
cases={arm:{'common_reference':metric(pos(h,t)-pos(G,t)),'common_fixed_reference':metric(pos(h,q)-pos(G,q))} for arm,h in H.items()}
rmse=[v['common_reference']['rmse_3d'] for v in cases.values()]
out={'experiment_id':'V2-P1-05-A','sequence':'07_1128_outdoor_campus','scope':'Conditional ENU antenna reference; same frozen RTK-only translation, no estimator fit; not independent ground truth','reference_rtk_holdout_rmse_m':ref['holdout']['rmse_3d'],'common_ref_n':len(t),'common_fixed_n':len(q),'repeats':cases,'rmse_3d_range_m':max(rmse)-min(rmse)}
(root/'paired_metrics.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps(out,indent=2))
