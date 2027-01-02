"""Posthoc only; map scores use one actual anchor, GNSS scores fixed AM cohort."""
import json,math,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5uv'));import audit_pair as a
sys.path.insert(0,str(U/'map5ak'));import score as sc
R=a.R
def lock(name,root):
 l=R.read(H/'INPUT_LOCK.json')[name];R.meta(l);R.tree(l,root)
def gnss(seq,candidate,h,prev,out):
 out.mkdir(parents=True,exist_ok=True);lock('map5AK-FPV2-'+seq+'-H',h);lock('map5AM-FPV2-'+seq+'-paired-score',prev)
 rep=R.read(prev/'report.json');r=R.read(out/'report.json');assert r['stage']=='completed' and r['source_plan']['candidate']==candidate
 assert all(R.read(h/'arm/input.json')[k]==R.read(out/'input.json')[k] for k in (a.I,a.L))
 Ht=sc.track(h/'arm/run/hf_local.tum');Gt=sc.track(out/'run/hf_local.tum');A=np.array(rep['H_to_reference_R']);b=np.array(rep['H_to_reference_t'])
 rows=R.read(prev/'score-rows.json');v=[];new=[]
 for x in rows:
  t=x['epoch_ns'];hpose=sc.interp(Ht,t,200000000);gpose=sc.interp(Gt,t,200000000)
  assert hpose is not None
  if gpose is None:continue
  ref=A@hpose[0]+b-np.array(x['errors_xyz_m']['H']);err=A@gpose[0]+b-ref
  v.append(err);new.append(dict(epoch_ns=t,errors_xyz_m=dict(x['errors_xyz_m'],**{candidate:err.tolist()})))
 assert len(new)>=.98*len(rows)
 e={k:a.metric([x['errors_xyz_m'][k] for x in new]) for k in new[0]['errors_xyz_m']}
 R.write(out/'paired-score.json',dict(stage='completed',sequence=seq,candidate=candidate,common_epochs=len(new),original_AM_epochs=len(rows),metrics=e,identical_H_transform=True,actual_GNSS_factors=r['actual_GNSS_factors'],gnss_graph_gate=r['gnss_graph_gate'],formal_accuracy=False,promotion=False));R.write(out/'score-rows.json',new);print(json.dumps(e),flush=True)
def map_score(seq,h,reference,out):
 lock('map5AK-MAG4D-'+seq+'-H',h);lock('map5AL-MAG4D-'+seq+'-paired-score',reference)
 r=R.read(out/'report.json');plan=r['plan'];src=R.read(out/'source.json')
 assert r['stage']=='completed' and r['map_graph_positive']
 rf=reference/'official-reference.csv';rr=R.read(reference/'report.json')['reference_receipt'];assert R.sha(rf)==rr['sha256']
 ref=sc.track(rf,True);T=np.array(r['actual_T_map_HF_world']);Z=np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])
 lh=a.track(h/'arm/run/lio_local.tum');th=a.track(h/'arm/run/hf_local.tum');tm=a.track(out/'run/hf_local.tum');assert np.array_equal(lh,a.track(out/'run/lio_local.tum'))
 t0=plan['bootstrap_ns']/1e9;B=Z@np.linalg.inv(a.at(lh,t0))
 # Known coordinate origin and published factory IMU->LiDAR translation,
 # same reference-frame hypothesis as earlier Map-5-SR1.
 origin=np.array([450700.,3951500.,100.]);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
 # Use one actual M-side anchor binding for H and M (common before anchor).
 # M and M-gap use identical bootstrap; H does not see reference or maps.
 rows=[];errors={}
 for t in range(math.ceil(plan['approval_ns']/1e9),int(min(th[-1,0],tm[-1,0]))+1):
  refp=sc.interp(ref,t*10**9,150000000);vals=[a.at(x,t) for x in (lh,th,tm)]
  if refp is None or any(v is None for v in vals):continue
  es={k:((K@P@E)[:3,3]+origin-refp[0]).tolist() for k,K,P in zip(('pure_LIO','H','M'),(B,T,T),vals)}
  rows.append(dict(epoch_s=t,errors_xyz_m=es))
 assert len(rows)>100
 def cohort(rws):return {k:a.metric([x['errors_xyz_m'][k] for x in rws]) for k in ('pure_LIO','H','M')} if rws else {}
 start,end=plan['gap_start_ns']/1e9,plan['gap_end_ns']/1e9
 scores={k:cohort(v) for k,v in [('all',rows),('gap',[x for x in rows if start<=x['epoch_s']<end]),('post_gap_30s',[x for x in rows if end<=x['epoch_s']<end+30])]}
 rep=dict(stage='completed',sequence=seq,arm=r['arm'],common_epochs=len(rows),metrics=scores,actual_map_factors=r['actual_factors']['MapAbsolute'],no_new_reference_fit=True,reference_assisted_upstream=True,formal_accuracy=False,promotion=False)
 R.write(out/'paired-score.json',rep);R.write(out/'score-rows.json',rows);print(json.dumps(rep),flush=True)
if __name__=='__main__':
 mode,seq,*args=sys.argv[1:]
 if mode=='gnss':gnss(seq,args[0],*map(Path,args[1:]))
 elif mode=='map':map_score(seq,*map(Path,args))
