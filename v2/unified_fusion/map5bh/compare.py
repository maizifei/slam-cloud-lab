"""Fault factor admission and default-disabled regression, with negative results preserved."""
import sys,csv,json
from pathlib import Path
import numpy as np
from receipts import R,lock
def readcsv(p):
 with p.open() as f:return list(csv.DictReader(f))
def fault(out,clean):
 lock('map5BG-MAG4D-campus09-M-restart-gap180-recovery',clean)
 q=R.read(out/'report.json');p=q['plan'];old=R.read(clean/'arm/report.json');assert p['fault_injection_only']
 dates=[x/1e9 for x in p['fault_source_ns']]
 d=readcsv(out/'run/map_prior_decisions.csv');rec=readcsv(out/'run/map_recovery_decisions.csv')
 rows=[]
 for t in dates:
  x=min(d,key=lambda x:abs(float(x['epoch'])-t));assert abs(float(x['epoch'])-t)<2e-6
  y=min(rec,key=lambda y:abs(float(y['epoch'])-t));assert abs(float(y['epoch'])-t)<2e-6
  rows.append(dict(epoch_s=t,event=x['event'],recovery=bool(int(y['recovery'])),witnesses=int(y['witnesses']),nominal=bool(int(y['nominal']))))
 bad=sum(x['event']=='submit' for x in rows)
 rep=dict(stage='completed',arm=p['arm'],injected=len(rows),injected_submitted=bad,injected_recovery_submitted=sum(x['event']=='submit' and x['recovery'] for x in rows),injected_graph_buffered=bad if q['map_graph_association_rejections']==0 else None,rows=rows,clean_factors=old['actual_factors'],fault_factors=q['actual_factors'],clean_max_step_m=old['max_step_m'],fault_max_step_m=q['max_step_m'],clean_rmse=R.read(clean/'arm/paired-score.json')['metrics']['all'][old['arm']]['rmse_m'],fault_rmse=R.read(out/'paired-score.json')['metrics']['all'][p['arm']]['rmse_m'],no_injected_admission=bad==0,formal_accuracy=False,promotion=False)
 R.write(out/'fault-report.json',rep);print(rep,flush=True)
def regression(case,out,old):
 lock('map4Y-'+case+'-s2',old)
 a=R.read(old/'report.json');b=R.read(out/'report.json');assert a['fingerprints']==b['fingerprints']
 # Exact CDR/factor lifecycle required; small numeric differences from asynchronous playback measured.
 for k in ('actual_factors','map_events','GNSS_lifecycle','GNSS_submit_epochs_ns'):assert a[k]==b[k],k
 f='arm/run/hf_local.tum';x=np.loadtxt(old/f);y=np.loadtxt(out/f)
 t=x[:,0];valid=(t>=y[0,0])&(t<=y[-1,0]);assert valid.mean()>.99
 dif=x[valid,1:4]-np.column_stack([np.interp(t[valid],y[:,0],y[:,i]) for i in range(1,4)])
 norm=np.linalg.norm(dif,axis=1);rep=dict(stage='completed',case=case,same_input_CDR=True,same_factors=b['actual_factors'],exact_GNSS_submission_epochs=True,paired_hf_samples=int(valid.sum()),trajectory_delta_rmse_m=float(np.sqrt(np.mean(norm**2))),trajectory_delta_p95_m=float(np.percentile(norm,95)),trajectory_delta_max_m=float(max(norm)),regression_gate=bool(np.sqrt(np.mean(norm**2))<=.02 and max(norm)<=.10),promotion=False)
 R.write(out/'regression.json',rep);print(rep,flush=True)
if __name__=='__main__':
 mode,*args=sys.argv[1:]
 if mode=='fault':fault(*map(Path,args))
 else:regression(args[0],*map(Path,args[1:]))
