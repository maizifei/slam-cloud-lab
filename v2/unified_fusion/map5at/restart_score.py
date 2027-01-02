"""One common post-approval cohort, matched physical anchor per initialization."""
import sys,json,math
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5uv'));import audit_pair as a
sys.path.insert(0,str(U/'map5ak'));import score as sc
R=a.R
def lock(n,p):
 x=R.read(H/'INPUT_LOCK.json')[n];R.meta(x);R.tree(x,p)
def run(paired,original,reference,out):
 out.mkdir(parents=True,exist_ok=True);seq='campus_day_fwd_09';lock('map5AK-MAG4D-'+seq+'-H',original);lock('map5AL-MAG4D-'+seq+'-paired-score',reference)
 names=('H-restart','M-restart','M-full-delayed');paths={n:paired/('map5AU-MAG4D-campus09-'+n) for n in names}
 for n,p in paths.items():
  assert R.read(p/'runtime-before/runtime-binaries.json')==R.read(p/'runtime-after/runtime-binaries.json')
  assert R.read(p/'arm/report.json')['stage']=='completed'
 dirs={k:v/'arm' for k,v in paths.items()};h=dirs['H-restart'];m=dirs['M-restart'];f=dirs['M-full-delayed'];base=original/'arm'
 Q={n:R.read(p/'input.json') for n,p in (('h',h),('m',m),('f',f),('base',base))}
 assert all(Q['h'][k]==Q['m'][k] for k in (a.I,a.L)) and all(Q['f'][k]==Q['base'][k] for k in (a.I,a.L)) and all(Q['f'][k]==Q['m'][k] for k in (a.A,a.M))
 Rm=R.read(m/'report.json');Rf=R.read(f/'report.json');plan=Rm['plan'];assert plan==dict(Rf['plan'],arm='M-restart')
 Z=np.array(R.read(m/'source.json')['source_bootstrap']['T_map_imu_at_bootstrap']);assert np.array_equal(Z,np.array(R.read(f/'source.json')['source_bootstrap']['T_map_imu_at_bootstrap']))
 T=np.array(Rm['actual_T_map_HF_world']);F=np.array(Rf['actual_T_map_HF_world'])
 lh=a.track(base/'run/lio_local.tum');B=Z@np.linalg.inv(a.at(lh,plan['bootstrap_ns']/1e9));ref=reference/'official-reference.csv';assert R.sha(ref)==R.read(reference/'report.json')['reference_receipt']['sha256'];rt=sc.track(ref,True)
 tr={'pure_LIO':lh,'H-full':a.track(base/'run/hf_local.tum'),'M-full-delayed':a.track(f/'run/hf_local.tum'),'H-restart':a.track(h/'run/hf_local.tum'),'M-restart':a.track(m/'run/hf_local.tum')}
 mats=dict(zip(tr,(B,F,F,T,T)));origin=np.array([450700.,3951500.,100.]);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
 rows=[]
 for t in range(math.ceil(plan['approval_ns']/1e9),int(min(z[-1,0] for z in tr.values()))+1):
  rp=sc.interp(rt,t*10**9,150000000);vals={k:a.at(z,t) for k,z in tr.items()}
  if rp is None or any(v is None for v in vals.values()):continue
  rows.append(dict(epoch_s=t,errors_xyz_m={k:((mats[k]@v@E)[:3,3]+origin-rp[0]).tolist() for k,v in vals.items()}))
 assert len(rows)>1000
 metrics={k:a.metric([r['errors_xyz_m'][k] for r in rows]) for k in tr}
 q=dict(stage='completed',common_epochs=len(rows),same_map_CDR=True,same_suffix_sensor_CDR=True,same_full_sensor_CDR=True,no_per_arm_reference_fit=True,metrics=metrics,map_full=Rf['actual_factors'],map_restart=Rm['actual_factors'],map_full_events=Rf['map_events'],map_restart_events=Rm['map_events'],reference_assisted_upstream=True,formal_accuracy=False,promotion=False)
 R.write(out/'report.json',q);R.write(out/'score-rows.json',rows);print(json.dumps(q),flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
