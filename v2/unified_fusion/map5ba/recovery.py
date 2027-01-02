"""Past-only recovery-consensus diagnostic on actual map rejection receipts.
Bounded translation correction is a separate global-output shadow, never an HF factor.
"""
import sys,csv,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from receipts import lock,H,U,R
def tr(p):
 x=np.loadtxt(p);assert x.shape[1]==8 and np.all(np.diff(x[:,0])>0);return x
def pose(v):
 T=np.eye(4);T[:3,3]=v[:3];T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();return T
def at(x,t,ready):
 k=int(np.searchsorted(x[:,0],t));assert 0<k<len(x) and x[k,0]<=ready and max(x[k,0]-t,t-x[k-1,0])<=.15
 if x[k,0]==t:return pose(x[k,1:])
 f=(t-x[k-1,0])/(x[k,0]-x[k-1,0]);T=np.eye(4);T[:3,3]=(1-f)*x[k-1,1:4]+f*x[k,1:4];T[:3,:3]=Slerp([0,1],Rotation.from_quat(x[k-1:k+1,4:]))([f]).as_matrix()[0];return T
def metrics(v):
 v=np.asarray(v);return dict(n=len(v),rmse_m=float(np.sqrt(np.mean((v*v).sum(1)))),horizontal_rmse_m=float(np.sqrt(np.mean((v[:,:2]**2).sum(1)))),vertical_rmse_m=float(np.sqrt(np.mean(v[:,2]**2)))) if len(v) else {}
def rot(T):return float(Rotation.from_matrix(T[:3,:3]).magnitude())
def agreement(batch):
 gaps=[];rotations=[]
 for i,x in enumerate(batch):
  for y in batch[i+1:]:
   moved=x['M']@np.linalg.inv(x['L'])@y['L'];gaps.append(float(np.linalg.norm(moved[:3,3]-y['M'][:3,3])));rotations.append(rot(np.linalg.inv(moved)@y['M']))
 return max(gaps),max(rotations)
def pass_consensus(batch):
 p,r=agreement(batch);return p<=.35 and r<=.05
def run(name,root,out):
 out.mkdir(parents=True,exist_ok=True);lock(name,root);arm=root/'arm';r=R.read(arm/'report.json');p=r['plan'];source=R.read(arm/'schedule.json')['observations'];T=np.array(r['actual_T_map_HF_world']);lio=tr(arm/'run/lio_local.tum');hf=tr(arm/'run/hf_local.tum')
 dec=list(csv.DictReader((arm/'run/map_prior_decisions.csv').open()));inn=list(csv.DictReader((arm/'run/map_prior_innovation.csv').open()));assert len(source)==len(dec)==len(inn)
 window=[];last_submit=p['approval_ns']/1e9;last=None;knots=[];checks=[];confirm=[];neg=[];negative_common=[];rejected=[]
 for x,d,j in zip(source,dec,inn):
  t=x['source_ns']/1e9;ready=max(x['delivery_ns']/1e9,float(d['process_state']));assert abs(t-float(d['epoch']))<2e-6 and abs(t-float(j['epoch']))<2e-6 and d['event'] in ('submit','innovation')
  if d['event']=='submit':
   last_submit=t;window=[];last=None
   if knots and np.linalg.norm(knots[-1]['target_m'])>1e-9:knots.append(dict(ready_s=ready,target_m=[0.,0.,0.],reason='actual_graph_resumed'))
   continue
  pos=float(j['position_m']);ang=float(j['rotation_rad']);rejected.append((t,pos,ang))
  if not (.75<pos<=8 and ang<=.15 and t-last_submit>=30):window=[];continue
  if last is not None and t-last>30:window=[]
  last=t;M=np.array(x['T']);L=at(lio,t,ready);F=T@at(hf,t,ready)
  # Relative geometry in 3 witnesses, independent of reference and graph residual.
  window=(window+[dict(t=t,M=M,L=L,correction=M[:3,3]-F[:3,3],index=x['index'])])[-3:]
  if len(window)<3:continue
  pi,ri=agreement(window);ok=pass_consensus(window);checks.append(dict(ready_s=ready,indices=[z['index'] for z in window],relative_pos_m=pi,relative_rot_rad=ri,pass_consensus=ok,age_since_last_graph_submit_s=t-last_submit))
  if not ok:continue
  target=np.median([z['correction'] for z in window],axis=0)
  if np.linalg.norm(target)>8:continue
  confirm.append(dict(source_s=t,ready_s=ready,indices=[z['index'] for z in window],relative_pos_m=pi,relative_rotation_rad=ri,target_m=target.tolist(),position_innovation_m=pos))
  knots.append(dict(ready_s=ready,target_m=target.tolist(),reason='three_consistent_rejected_matches'))
  # Inject one bogus independent map translation; separately demonstrate common-mode ambiguity.
  corrupt=[dict(z,M=z['M'].copy()) for z in window];corrupt[1]['M'][:3,3]+=np.array([3.,0.,0.]);neg.append(not pass_consensus(corrupt))
  common=[dict(z,M=z['M'].copy()) for z in window]
  for z in common:z['M'][:3,3]+=np.array([3.,0.,0.])
  negative_common.append(pass_consensus(common))
 # Apply a separate output correction only after all witnesses have arrived.
 # Fixed 0.25m/s translation slew, no attitude/graph rewrite.
 score=R.read(arm/'score-rows.json');key=r['arm'] if r['arm'] in score[0]['errors_xyz_m'] else 'M'
 # Integrate exactly at all event and score epochs, no interpolation from future.
 target=np.zeros(3);offset=np.zeros(3);last=score[0]['epoch_s'];ix=0;rows=[]
 def advance(t):
  nonlocal offset,last
  dt=max(0.,t-last);v=target-offset;norm=np.linalg.norm(v)
  if norm:offset+=v*min(1.,.25*dt/norm)
  last=max(last,t)
 for x in score:
  t=x['epoch_s']
  while ix<len(knots) and knots[ix]['ready_s']<=t:
   advance(knots[ix]['ready_s']);target=np.array(knots[ix]['target_m']);ix+=1
  advance(t);err=np.array(x['errors_xyz_m'][key]);rows.append(dict(epoch_s=t,baseline_error_m=err.tolist(),shadow_error_m=(err+offset).tolist(),translation_offset_m=offset.tolist()))
 result=dict(stage='completed',arm=r['arm'],rejected=len(rejected),first_rejection_s=rejected[0][0] if rejected else None,last_rejection_s=rejected[-1][0] if rejected else None,recovery_confirmations=len(confirm),first_recovery=confirm[0] if confirm else None,consensus_attempts=len(checks),single_bad_witness_rejected=sum(neg),single_bad_witness_trials=len(neg),common_mode_wrong_translation_still_passes=sum(negative_common),common_mode_negative_trials=len(negative_common),score={'actual_HF':metrics([x['baseline_error_m'] for x in rows]),'bounded_translation_output_shadow':metrics([x['shadow_error_m'] for x in rows])},max_shadow_offset_m=float(max(np.linalg.norm(x['translation_offset_m']) for x in rows)),score_reference_not_used_for_recovery=True,translation_only_postprocessing_of_archived_causal_state=True,actual_new_HF_factors=0,formal_accuracy=False,promotion=False)
 R.write(out/'report.json',result);R.write(out/'consensus.json',dict(checks=checks,confirmations=confirm,knots=knots));R.write(out/'shadow-score-rows.json',rows);print(json.dumps(result,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
