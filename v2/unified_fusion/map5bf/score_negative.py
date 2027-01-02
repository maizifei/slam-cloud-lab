"""Same diagnostic coordinate contract; zero-map admission is a valid negative."""
import sys,math,json
from pathlib import Path
import numpy as np
from receipts import lock,H,U,R
sys.path.insert(0,str(U/'map5uv'));import audit_pair as a
sys.path.insert(0,str(U/'map5ak'));import score as sc
def run(seq,h,reference,arm,out):
 out.mkdir(parents=True,exist_ok=True)
 lock('map5AK-MAG4D-'+seq+'-H',h);lock('map5AL-MAG4D-'+seq+'-paired-score',reference)
 r=R.read(arm/'report.json');plan=r['plan'];src=R.read(arm/'source.json')
 assert r['stage']=='completed' and r['exact_shared_sensor_CDR']
 q=R.read(arm/'input.json');hq=R.read(h/'arm/input.json');assert all(q[k]==hq[k] for k in (a.I,a.L))
 rf=reference/'official-reference.csv';rr=R.read(reference/'report.json')['reference_receipt'];assert R.sha(rf)==rr['sha256']
 ref=sc.track(rf,True);T=np.array(r['actual_T_map_HF_world']);Z=np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])
 lh=a.track(h/'arm/run/lio_local.tum');th=a.track(h/'arm/run/hf_local.tum');tm=a.track(arm/'run/hf_local.tum');assert np.array_equal(lh,a.track(arm/'run/lio_local.tum'))
 B=Z@np.linalg.inv(a.at(lh,plan['bootstrap_ns']/1e9));origin=np.array([450700.,3951500.,100.]);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
 rows=[]
 for t in range(math.ceil(plan['approval_ns']/1e9),int(min(th[-1,0],tm[-1,0]))+1):
  rp=sc.interp(ref,t*10**9,150000000);vals=[a.at(x,t) for x in (lh,th,tm)]
  if rp is None or any(v is None for v in vals):continue
  rows.append(dict(epoch_s=t,errors_xyz_m={k:((K@P@E)[:3,3]+origin-rp[0]).tolist() for k,K,P in zip(('pure_LIO','H','M'),(B,T,T),vals)}))
 assert len(rows)>100
 def scores(v):return {k:a.metric([x['errors_xyz_m'][k] for x in v]) for k in ('pure_LIO','H','M')} if v else {}
 start,end=plan['gap_start_ns']/1e9,plan['gap_end_ns']/1e9
 rep=dict(stage='completed',sequence=seq,arm=r['arm'],common_epochs=len(rows),metrics={'all':scores(rows),'gap':scores([x for x in rows if start<=x['epoch_s']<end]),'post_gap_30s':scores([x for x in rows if end<=x['epoch_s']<end+30])},actual_map_factors=r['actual_factors']['MapAbsolute'],map_graph_positive=r['map_graph_positive'],continuity_gate=r['continuity_gate'],diagnostic_negative_preserved=not r['map_graph_positive'],reference_assisted_upstream=True,no_new_reference_fit=True,formal_accuracy=False,promotion=False)
 R.write(out/'paired-score.json',rep);R.write(out/'score-rows.json',rows);print(json.dumps(rep,allow_nan=False),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
