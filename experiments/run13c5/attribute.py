"""Post-hoc decomposition in HF world: reference rotation, anchor translation, residual.
Not an online correction; no pose fitting to GT. Compare identical outage epochs."""
import json,pathlib,sys
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
B=pathlib.Path(sys.argv[1]);E=pathlib.Path(sys.argv[2]);O=pathlib.Path(sys.argv[3]);O.mkdir(parents=True,exist_ok=True)
A=json.loads((B/'input_audit.json').read_text());C=json.loads((E/'evaluation.json').read_text())
G=np.loadtxt(E/'groundtruth_utc_raw.tum');ant=np.array(A['antenna_in_imu'])
M=json.loads((B/'rtk_matches.json').read_text());accepted=sorted({x['rtk_utc'] for x in M if 0<=x['dt']<=.25 and x['q']==1 and x['cov_valid']})
gaps=[(a,b) for a,b in zip(accepted,accepted[1:]) if b-a>=25]
def pos(a,t):return np.stack([np.interp(t,a[:,0],a[:,j]) for j in (1,2,3)],axis=1)
def rm(x):return float(np.sqrt(np.mean(x*x)))
out={}
for v in ('R0','R1','R2','R3','R4','R5'):
 p=B/v
 if not p.exists():continue
 l=np.loadtxt(p/'lio_local.tum');hf=np.loadtxt(p/'hf_optimized.tum')
 # Reference transform T_hf_world_lio_world, emitted with optimized state.
 al=np.genfromtxt(p/'reference_alignment.csv',delimiter=',',names=True)
 t0=al['timestamp'];assert np.all(np.diff(t0)>0)
 rot=Rotation.from_quat(np.column_stack([al[k] for k in ('qx','qy','qz','qw')]))
 hq=Slerp(hf[:,0],Rotation.from_quat(hf[:,4:8]));lq=Slerp(l[:,0],Rotation.from_quat(l[:,4:8]))
 trans=np.column_stack([t0,*[al[k] for k in ('tx','ty','tz')]])
 lo=max(l[0,0],hf[0,0],t0[0],G[0,0]);hi=min(l[-1,0],hf[-1,0],t0[-1],G[-1,0])
 lock=float((p/'heading_alignment.txt').read_text().split()[0]);results=[]
 for a,b in gaps:
  if a<max(lo,lock) or b-1>hi:continue
  t=np.arange(a,b,1.);r=Slerp(t0,rot)(t);tr=pos(trans,t)
  lp=pos(l,t)+lq(t).apply(ant);hp=pos(hf,t)+hq(t).apply(ant)
  pred=r.apply(lp)+tr;res=hp-pred
  # Center rotation about LIO position at outage entry, so decomposition
  # separates trajectory tilt from motion of the entry anchor.
  fr=r[0].apply(lp-lp[0]);change=r.apply(lp-lp[0])-fr
  anchor=r.apply(np.repeat(lp[:1],len(t),axis=0))+tr-pred[0]
  rd=res-res[0];actual=hp-hp[0];ref=pos(G,t)-pos(G,t[:1])
  err=actual-ref;frozen_err=fr-ref
  closure=actual-fr-change-anchor-rd
  z=lambda x:dict(endpoint=float(x[-1,2]),rms=rm(x[:,2]))
  results.append(dict(start_s=a-A['bag_start_utc'],interfix_s=b-a,entry_ref_rpy_deg=r[0].as_euler('xyz',degrees=True).tolist(),exit_ref_rpy_deg=r[-1].as_euler('xyz',degrees=True).tolist(),reference_rot_delta_deg=float(np.rad2deg((r[0].inv()*r[-1]).magnitude())),mapping_residual_3d_rms=float(np.sqrt(np.mean(np.sum(res*res,axis=1)))),hf_error_z=z(err),frozen_entry_rotation_error_z=z(frozen_err),rotation_change_z=z(change),anchor_motion_z=z(anchor),residual_change_z=z(rd),closure_max_m=float(np.max(np.linalg.norm(closure,axis=1)))))
  np.savetxt(O/f'{v}_{int(b-a)}s_{int(a)}_decomp.csv',np.column_stack([t,err[:,2],frozen_err[:,2],change[:,2],anchor[:,2],rd[:,2]]),delimiter=',',header='utc,hf_rel_error_z,frozen_entry_rotation_error_z,rotation_change_z,anchor_motion_z,residual_change_z',comments='')
 out[v]=results
(O/'alignment_attribution.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
