"""Compare positions at antenna centre using estimator's own IMU attitude.
Reference is ENU antenna hypothesis, not certified independent ground truth.
Never fit an estimator trajectory to the reference."""
import json, pathlib, sys
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
P=pathlib.Path(sys.argv[1]); E=pathlib.Path(sys.argv[2]); O=pathlib.Path(sys.argv[3]);O.mkdir(parents=True,exist_ok=True)
A=json.loads((P/'input_audit.json').read_text())
B=json.loads((E/'evaluation.json').read_text())
C=next(x for x in B['candidate_ranking'] if x['axis']=='ENU' and x['point']=='antenna')
G=np.loadtxt(E/'groundtruth_utc_raw.tum')
R=np.loadtxt(E/'rtk_enu.csv',delimiter=',',skiprows=1)
H=np.loadtxt(P/'R0/traj_online.txt')
L=np.loadtxt(P/'R0/lio_local.tum')
lever=np.array(A['antenna_in_imu'])-np.array(A['base_in_imu'])
# traj_online position = base centre; rotation = ENU<-IMU.
H[:,1:4]+=Rotation.from_quat(H[:,4:8]).apply(lever)
G[:,1:4]+=np.array(C['shift'])
def pos(a,t):
 return np.stack([np.interp(t,a[:,0],a[:,j]) for j in range(1,4)],axis=1)
def metric(x):
 if not len(x):return {'n':0}
 return {'n':len(x),'rmse_3d':float(np.sqrt(np.mean(np.sum(x*x,axis=1)))),'rmse_xy':float(np.sqrt(np.mean(np.sum(x[:,:2]**2,axis=1)))),'rmse_z':float(np.sqrt(np.mean(x[:,2]**2))),'mean_z':float(np.mean(x[:,2])),'p95_3d':float(np.quantile(np.linalg.norm(x,axis=1),.95))}
t=G[(G[:,0]>=H[0,0])&(G[:,0]<=H[-1,0]),0]
assert len(t)>10
x=pos(H,t);g=pos(G,t);err=x-g
q=R[(R[:,4]==1)&(R[:,0]>=max(H[0,0],G[0,0]))&(R[:,0]<=min(H[-1,0],G[-1,0]))]
u=q[:,0];h=pos(H,u);gt=pos(G,u);r=q[:,1:4]
# Compare three trajectories on exactly the same fixed epochs, and use the
# same reference conversion selected in B2. GNSS is input, not independent truth.
out={'reference_condition':'ENU antenna with initial RTK translation; not certified independent truth','reference_rtk_holdout':C['holdout'],'top_reference_candidates':B['candidate_ranking'][:3],'yaw_diagnostics_90s': B['yaw_diagnostics_90s'][:3],'hf_antenna_vs_reference':metric(err),'fixed_epoch_hf_vs_reference':metric(h-gt),'fixed_epoch_rtk_vs_reference':metric(r-gt),'fixed_epoch_hf_vs_rtk':metric(h-r),'relative_start_translation_only':metric(err-err[0]),'coverage_s':float(t[-1]-t[0]),'hf_position_jump_max_m':float(np.max(np.linalg.norm(np.diff(H[:,1:4],axis=0),axis=1)))}
# Relative displacement errors with fixed elapsed time, no fitted alignment.
out['relative_windows']={}
for dt in [1,10,30,60]:
 i=t[t+dt<=t[-1]];out['relative_windows'][str(dt)]=metric((pos(H,i+dt)-pos(H,i))-(pos(G,i+dt)-pos(G,i)))
# Time offset sensitivity is diagnostic, never use it to select the primary metric.
out['reference_time_offset_diagnostics']={}
for offset in [-1.,-.5,-.25,0.,.25,.5,1.]:
 k=t[(t+offset>=G[0,0])&(t+offset<=G[-1,0])]
 out['reference_time_offset_diagnostics'][str(offset)]=metric(pos(H,k)-pos(G,k+offset))
np.savetxt(O/'hf_antenna_errors.csv',np.column_stack([t,x,g,err]),delimiter=',',header='utc,hf_e,hf_n,hf_u,ref_e,ref_n,ref_u,de,dn,du',comments='')
(O/'antenna_metrics.json').write_text(json.dumps(out,indent=2))
# Full-run coverage is an explicit gate, never silently report a prefix as full.
if 'bag_end_utc' in A:
  summary=json.loads((P/'R0/adapter_summary.json').read_text())
  expected=A['written']['/livox/lidar']
  out['coverage_gate']={'expected_lidar':expected,'lio_received':summary['lio_received'],'lio_submitted':summary['lio_submitted'],'lio_end_gap_s':float(A['bag_end_utc']-L[-1,0]),'hf_end_gap_s':float(A['bag_end_utc']-H[-1,0])}
  out['coverage_gate']['pass']=bool(summary['lio_received']>=.98*expected and summary['lio_submitted']>=.97*expected and abs(A['bag_end_utc']-L[-1,0])<2 and abs(A['bag_end_utc']-H[-1,0])<2)
  (O/'antenna_metrics.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
if 'coverage_gate' in out:assert out['coverage_gate']['pass'],'full sequence coverage gate failed'

