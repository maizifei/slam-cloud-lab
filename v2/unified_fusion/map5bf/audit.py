"""Audit actual graph, correspondence and recovery policy; do not equate submissions with buffering."""
import sys,json,collections,csv
from pathlib import Path
import numpy as np
from receipts import H,U,R
sys.path.insert(0,str(U/'map5at'));import restart as st
p=st.p;a=st.a;I,L,G,A,M=st.I,st.L,st.G,st.A,st.M
def run(out):
 d=out/'run';q=p.read(out/'input.json');src=p.read(out/'source.json');plan=p.read(out/'plan.json');s=p.read(d/'adapter_summary.json');ex=p.read(out/'execution.json')
 assert ex['player_exit']==ex['estimator_exit']==0 and ex['estimator_alive'] and p.fingerprint(p.rows(out/'bag'))==q
 assert a.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'] and a.nsrows(d/'map_prior_received_ns.txt')==q[M]['header_ns']
 assert not s['heading_locked'] and G not in q and not(d/'gnss_received_ns.txt').exists() and s['lio_pending_at_shutdown']==s['map_pending']==0
 lio=a.track(d/'lio_local.tum');tr=a.track(d/'hf_local.tum');assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
 by,bad,mx=a.factor(d,s);assert not by['GNSS_fixed']
 rows=a.rows(d/'map_prior_anchor.csv');assert [x['event'] for x in rows]==['capture','received','bound'] and all(int(x['source_ns'])==plan['bootstrap_ns'] for x in rows)
 W,Z,T=map(a.csvpose,rows);assert np.max(abs(Z-np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])))<1e-8 and np.max(abs(T@W-Z))<1e-8
 assert float(rows[0]['lo_s'])<=plan['bootstrap_ns']/1e9<=float(rows[0]['hi_s']) and 0<float(rows[0]['hi_s'])-float(rows[0]['lo_s'])<=.075
 assert abs(float(rows[2]['state_s'])-plan['approval_ns']/1e9)<=.075
 dec=a.rows(d/'map_prior_decisions.csv');innov=a.rows(d/'map_prior_innovation.csv');ev=collections.Counter(x['event'] for x in dec)
 accepted=[x for x in dec if x['event']=='submit'];assert len(dec)==q[M]['count']==plan['clean_map_count']==s['map_seen']==s['map_submitted']+s['map_rejected']
 assert len(accepted)==s['map_submitted'] and ev['nonmonotonic']==0 and len(innov)==ev['submit']+ev['innovation']
 assert np.max(abs(np.array([float(x['epoch']) for x in dec])-np.array(q[M]['header_ns'])*1e-9))<2e-6
 def us(x):return round(float(x)*1e6)
 # Count actual buffered factors separately from any core association failures.
 actual=list(by['MapAbsolute'])+[round(x['source_ns']/1e3) for x in bad if x['factor']=='MapAbsolute']
 st.old.full.epochs_match(actual,[us(x['epoch']) for x in accepted])
 recfile=d/'map_recovery_decisions.csv';rec={}
 if plan['diagnostic_recovery']:
  rr=a.rows(recfile);assert len(rr)==len(innov)
  for x,y in zip(rr,innov):
   assert abs(float(x['epoch'])-float(y['epoch']))<2e-6
   pos=float(y['position_m']);rot=float(y['rotation_rad']);nom=pos<=.75 and rot<=.3;recover=bool(int(x['recovery']))
   assert bool(int(x['nominal']))==nom and bool(int(y['pass']))==(nom or recover)
   if recover:
    assert not nom and .75<pos<=8 and rot<=.15 and int(x['witnesses'])==3 and float(x['consensus_pos_m'])<=.35 and float(x['consensus_rot_rad'])<=.05
    rec[us(x['epoch'])]=x
 else:
  assert not recfile.exists() and all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in innov)
 assert sum(int(x['pass']) for x in innov)==len(accepted)
 source={round(int(x['source_ns'])/1e3):x['record']['measurement']['position_m'] for x in src['map_rows']};assert len(source)==len(dec)
 ages=[]
 for x in accepted:
  age=float(x['process_state'])-float(x['epoch']);assert 0<=age<=plan['diagnostic_map_age_s']+1e-6 and abs(float(x['witness'])-float(x['epoch']))<=.0250001;ages.append(age)
  t=us(x['epoch']);k=min((t-1,t,t+1),key=lambda j:0 if j in source else 1);assert k in source
  expected=T[:3,:3].T@(np.array(source[k])-T[:3,3]);assert np.max(abs(expected-np.array([float(x[z]) for z in ('zx','zy','zz')])))<1e-7
  assert abs(float(x['sigma_rot'])-.2)<1e-12 and abs(float(x['sigma_pos'])-(1.5 if t in rec else .5))<1e-12
 assert all(q[k]==p.read(out/'expected-shared.json')[k] for k in (I,L));gap=float(np.max(np.diff(tr[:,0])));step=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1)))
 rep=dict(stage='completed',sequence=plan['sequence'],arm=plan['arm'],actual_factors={k:len(v) for k,v in by.items()},map_adapter_submissions=len(accepted),map_graph_association_rejections=sum(x['factor']=='MapAbsolute' for x in bad),association_rejections=bad,association_max_s=mx,summary=s,map_events=dict(ev),recovery_submissions=len(rec),historical_submissions=sum(age>.5 for age in ages),max_accepted_state_age_s=max(ages,default=None),map_innovation_position_m=st.old.full.m.stats([float(x['position_m']) for x in innov]),exact_shared_sensor_CDR=True,actual_T_map_HF_world=T.tolist(),plan=plan,continuity_gate=gap<=1 and step<=2,max_gap_s=gap,max_step_m=step,map_graph_positive=bool(by['MapAbsolute']),formal_accuracy=False,promotion=False)
 p.write(out/'report.json',rep);print(json.dumps(rep,allow_nan=False),flush=True)
if __name__=='__main__':run(Path(sys.argv[1]))
