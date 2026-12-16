"""Paired comparison on identical input, reference conversion and epochs.
2x2 tilt-axis / yaw-axis rotation random-walk constraints factorial. No estimator-to-truth fit."""
import json,pathlib,csv,yaml
import numpy as np
from scipy.spatial.transform import Rotation
B=pathlib.Path('evidence/run13b');E=pathlib.Path('evidence/run13b2');O=pathlib.Path('evidence/run13e2c');O.mkdir(parents=True,exist_ok=True)
A=json.loads((B/'input_audit.json').read_text());C=json.loads((E/'evaluation.json').read_text())
ref=next(c for c in C['candidate_ranking'] if c['axis']=='ENU' and c['point']=='antenna')
G=np.loadtxt(E/'groundtruth_utc_raw.tum');G[:,1:4]+=np.array(ref['shift'])
F=np.loadtxt(E/'rtk_enu.csv',delimiter=',',skiprows=1)
lever=np.array(A['antenna_in_imu'])-np.array(A['base_in_imu'])
def pos(a,t):return np.stack([np.interp(t,a[:,0],a[:,j]) for j in range(1,4)],axis=1)
def metric(e):
 if not len(e):return {'n':0}
 return dict(n=len(e),rmse_3d=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),rmse_xy=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),rmse_z=float(np.sqrt(np.mean(e[:,2]**2))),p95_3d=float(np.quantile(np.linalg.norm(e,axis=1),.95)),max_3d=float(np.max(np.linalg.norm(e,axis=1))))
def jumps(a):
 d=np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1);i=int(d.argmax())
 return dict(max_m=float(d[i]),t=float(a[i+1,0]),dt_s=float(a[i+1,0]-a[i,0]))
names=['C00','C10','C01','C11'];H={};L={};result={};params={};origin=np.array(json.loads((B/'C00/enu_origin.json').read_text()))
for v in names:
 R=B/v
 params[v]=yaml.safe_load((R/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
 assert np.allclose(origin,np.array(json.loads((R/'enu_origin.json').read_text())),rtol=0,atol=1e-8),'ENU origins differ; need explicit coordinate conversion'
 h=np.loadtxt(R/'traj_online.txt');l=np.loadtxt(R/'lio_local.tum');local=np.loadtxt(R/'hf_odom.tum')
 assert all(np.isfinite(a).all() and np.all(np.diff(a[:,0])>0) for a in (h,l,local))
 h[:,1:4]+=Rotation.from_quat(h[:,4:8]).apply(lever)
 H[v]=h;L[v]=l
 summary=json.loads((R/'adapter_summary.json').read_text());expected=A['written']['/livox/lidar']
 assert summary['lio_received']>=.98*expected and summary['lio_submitted']>=.97*expected and A['bag_end_utc']-h[-1,0]<2 and A['bag_end_utc']-l[-1,0]<2,'full coverage failed'
 result[v]=dict(summary=summary,heading_lock_after_start_s=float((R/'heading_alignment.txt').read_text().split()[0])-A['bag_start_utc'],global_jump=jumps(h),local_odom_jump=jumps(local),lio_jump=jumps(l))
lo=max([G[0,0]]+[x[0,0] for x in H.values()]);hi=min([G[-1,0]]+[x[-1,0] for x in H.values()])
t=G[(G[:,0]>=lo)&(G[:,0]<=hi),0];assert len(t)>100
g=pos(G,t)
q=F[(F[:,4]==1)&(F[:,0]>=lo)&(F[:,0]<=hi)]
qg=pos(G,q[:,0]);assert len(q)>100
for v in names:
 result[v]['common_reference']=metric(pos(H[v],t)-g)
 result[v]['common_fixed_reference']=metric(pos(H[v],q[:,0])-qg)
 result[v]['common_fixed_vs_rtk']=metric(pos(H[v],q[:,0])-q[:,1:4])
 result[v]['common_reference_relative_from_first']=metric((pos(H[v],t)-g)-(pos(H[v],t[:1])-g[:1]))
 # Check raw LIO between replays, not a variant-dependent ground truth fit.
 result[v]['lio_replay_vs_C00']=metric(pos(L[v],t)-pos(L['C00'],t))
 np.savetxt(O/f'{v}_common_errors.csv',np.column_stack([t,pos(H[v],t),g,pos(H[v],t)-g]),delimiter=',',header='utc,e,n,u,ref_e,ref_n,ref_u,de,dn,du',comments='')
M=json.loads((B/'rtk_matches.json').read_text());accepted=sorted({x['rtk_utc'] for x in M if 0<=x['dt']<=.25 and x['q']==1 and x['cov_valid']})
gaps=[]
for a,b in zip(accepted,accepted[1:]):
 if b-a<5 or a<lo or b>hi:continue
 tt=np.array(sorted(set([a,b-1]+[float(x) for x in G[:,0] if a<x<b-1])))
 gtwin=G[(G[:,0]>=a-1)&(G[:,0]<=b+1),0]
 if len(gtwin)<2 or np.max(np.diff(gtwin))>2 or gtwin[0]>a or gtwin[-1]<b:continue
 g=pos(G,tt);post=G[(G[:,0]>=b)&(G[:,0]<=min(b+10,hi)),0]
 item=dict(start_s=a-A['bag_start_utc'],last_fixed_utc=a,next_fixed_utc=b,interfix_s=b-a,source_q1_between=int(np.sum((F[:,0]>a)&(F[:,0]<b)&(F[:,4]==1))),variants={})
 for v in names:
  x=pos(H[v],tt);e=x-g;rel=e-e[0]
  item['variants'][v]=dict(relative_during=metric(rel),absolute_during=metric(e),pre_return_relative_xyz=rel[-1].tolist(),pre_return_relative_3d=float(np.linalg.norm(rel[-1])),post_return_10s=metric(pos(H[v],post)-pos(G,post)),recovery_jump=jumps(H[v][(H[v][:,0]>=b-1)&(H[v][:,0]<=min(b+10,hi))]))
 gaps.append(item)
from factorial import verify_parameters, effects, factor_counts
verify_parameters(params)
assert all(params[v]["adapter"].get("gnss_rate_hz")==1 for v in names),"1 Hz adapter required"
counts={v:factor_counts(B/v) for v in names}
integrity=all(result[v]['lio_replay_vs_C00']['rmse_3d']<=.02 and counts[v]['rejects']==0 for v in names)
out=dict(conditions=names,common_ref_n=len(t),common_fixed_n=len(q),reference_supported=C['candidate_ranking'][0]['axis']=='ENU' and C['candidate_ranking'][0]['point']=='antenna',reference_rtk_holdout_rmse_m=ref['holdout']['rmse_3d'],variants=result,gaps=gaps,factor_counts=counts,factorial={k:effects({v:result[v]['common_reference'][k] for v in names}) for k in ('rmse_3d','rmse_xy','rmse_z')},all_integrity_pass=integrity,limitation='Conditional ENU antenna reference; no estimator-to-truth fit or promotion.')
(O/'paired_metrics.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
assert integrity,'factor or LIO integrity failed'
