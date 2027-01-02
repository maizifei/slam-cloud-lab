"""Same AU source-qualified restart, same exact anchor, only thin map CDR."""
import sys,math,json
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(H));import gate
sys.path.insert(0,str(U/'map5at'));import restart as st
p=st.p;R=st.R;I,L,A,M=st.I,st.L,st.A,st.M;a=st.a
def prep(arm,source,match,h,control,out):
 gate.lock('map5AU-MAG4D-campus09-M-restart',control)
 g,_=gate.qualify('MAG4D',source);assert g['selected'] and g['selected']['start_s']==14 and g['uses_only_packets_arrived_at_decision']
 st.prep('M-restart',source,match,h,out)
 q=p.read(out/'input.json');assert q==p.read(control/'arm/input.json');plan=p.read(out/'plan.json');assert plan==p.read(control/'arm/plan.json') and g['cut_header_ns']==plan['static_window_start_ns']
 sch=p.read(out/'schedule.json');src=p.read(out/'source.json');rows=sch['observations'];assert len(rows)==212
 c=(plan['approval_ns']+rows[-1]['source_ns'])//2;start,end=c-90*10**9,c+90*10**9
 if arm=='M-restart-gap180':keep=[x for x in rows if not start<=x['source_ns']<end]
 elif arm=='M-restart-sparse20':
  keep=[]
  for x in rows:
   if not keep or x['source_ns']-keep[-1]['source_ns']>=20*10**9:keep.append(x)
 else:raise ValueError(arm)
 assert 20<len(keep)<len(rows)
 allowed={x['source_ns'] for x in keep};sch.update(observations=keep,withheld=[x for x in rows if x['source_ns'] not in allowed])
 data=[x for x in p.rows(out/'bag') if x[0]!=M or p.epoch(x[2]) in allowed]
 new=st.writebag(out,data,[I,L,A,M]);assert all(new[k]==q[k] for k in (I,L,A)) and new[M]['count']==len(keep)
 src['map_rows']=[x for x in src['map_rows'] if x['source_ns'] in allowed]
 plan.update(arm=arm,clean_map_count=len(keep),scheduled_indices=[x['index'] for x in keep],gap_start_ns=start,gap_end_ns=end,removed_map_observations=len(rows)-len(keep),fixed_coverage_schedule=True,causal_source_gate_qualified=True,real_online_gate_implemented=False)
 for name,obj in [('source',src),('schedule',sch),('plan',plan),('causal-gate',g)]:p.write(out/(name+'.json'),obj)
 print(plan,flush=True)
def score(arm,out,base,paired):
 gate.lock('map5AU-MAG4D-campus09-M-restart',base);gate.lock('map5AU-campus09-paired-score',paired)
 r=p.read(out/'report.json');old=p.read(base/'arm/report.json');plan=r['plan'];assert r['stage']=='completed' and r['continuity_gate'];assert r['exact_shared_sensor_CDR']
 assert all(p.read(out/'input.json')[k]==p.read(base/'arm/input.json')[k] for k in (I,L,A))
 T=np.array(r['actual_T_map_HF_world']);P=np.array(old['actual_T_map_HF_world']);E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412]
 tr=a.track(out/'run/hf_local.tum');reftr=a.track(base/'arm/run/hf_local.tum');assert np.array_equal(a.track(out/'run/lio_local.tum'),a.track(base/'arm/run/lio_local.tum'))
 rows=[]
 for row in p.read(paired/'score-rows.json'):
  t=row['epoch_s'];v=a.at(tr,t);prev=a.at(reftr,t)
  if v is None or prev is None:continue
  err=row['errors_xyz_m'];err[arm]=(np.array(err['M-restart'])+(T@v@E)[:3,3]-(P@prev@E)[:3,3]).tolist();rows.append(row)
 assert len(rows)>=.99*p.read(paired/'report.json')['common_epochs']
 def scores(rows):
  return {k:a.metric([x['errors_xyz_m'][k] for x in rows]) for k in ('pure_LIO','H-restart','M-restart',arm)} if rows else {}
 start,end=plan['gap_start_ns']/1e9,plan['gap_end_ns']/1e9
 z=dict(stage='completed',arm=arm,common_epochs=len(rows),actual_map_factors=r['actual_factors']['MapAbsolute'],map_events=r['map_events'],metrics={'all':scores(rows),'middle_180s':scores([x for x in rows if start<=x['epoch_s']<end]),'post_middle_30s':scores([x for x in rows if end<=x['epoch_s']<end+30])},unchanged_source_and_anchor_CDR=True,reference_assisted_upstream=True,actual_online_gate=False,formal_accuracy=False,promotion=False)
 p.write(out/'paired-score.json',z);p.write(out/'score-rows.json',rows);print(json.dumps(z),flush=True)
if __name__=='__main__':
 mode,arm,*args=sys.argv[1:]
 if mode=='prep':prep(arm,*map(Path,args))
 elif mode=='score':score(arm,*map(Path,args))
