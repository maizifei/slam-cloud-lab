"""Score candidate on exact AU common cohort, including fully audited negative outcomes."""
import sys,json
from pathlib import Path
import numpy as np
from receipts import lock,H,U,R
sys.path.insert(0,str(U/'map5uv'));import audit_pair as a
def campus(arm,out,control,paired):
 lock('map5AU-MAG4D-campus09-M-restart',control);lock('map5AU-campus09-paired-score',paired)
 r=R.read(arm/'report.json');old=R.read(control/'arm/report.json');plan=r['plan'];name=r['arm'];assert r['stage']=='completed' and r['exact_shared_sensor_CDR']
 q=R.read(arm/'input.json');b=R.read(control/'arm/input.json');assert all(q[k]==b[k] for k in (a.I,a.L,a.A))
 T=np.array(r['actual_T_map_HF_world']);P=np.array(old['actual_T_map_HF_world']);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
 tr=a.track(arm/'run/hf_local.tum');base=a.track(control/'arm/run/hf_local.tum');assert np.array_equal(a.track(arm/'run/lio_local.tum'),a.track(control/'arm/run/lio_local.tum'))
 rows=[]
 for x in R.read(paired/'score-rows.json'):
  t=x['epoch_s'];v=a.at(tr,t);w=a.at(base,t)
  if v is None or w is None:continue
  e=x['errors_xyz_m'];e[name]=(np.array(e['M-restart'])+(T@v@E)[:3,3]-(P@w@E)[:3,3]).tolist();rows.append(x)
 assert len(rows)>=.99*R.read(paired/'report.json')['common_epochs']
 def scores(v):return {k:a.metric([x['errors_xyz_m'][k] for x in v]) for k in ('pure_LIO','H-restart','M-restart',name)} if v else {}
 start,end=plan['gap_start_ns']/1e9,plan['gap_end_ns']/1e9
 rep=dict(stage='completed',arm=name,common_epochs=len(rows),metrics={'all':scores(rows),'gap':scores([x for x in rows if start<=x['epoch_s']<end]),'post_gap_30s':scores([x for x in rows if end<=x['epoch_s']<end+30])},actual_map_factors=r['actual_factors']['MapAbsolute'],continuity_gate=r['continuity_gate'],map_graph_positive=r['map_graph_positive'],unchanged_sensor_anchor_CDR=True,reference_assisted_upstream=True,formal_accuracy=False,promotion=False)
 R.write(out/'paired-score.json',rep);R.write(out/'score-rows.json',rows);print(json.dumps(rep,allow_nan=False),flush=True)
if __name__=='__main__':campus(*map(Path,sys.argv[1:]))
