"""Frozen BF runtime; compose exact prefetch timing, fault intervention, or Circle controls."""
import sys,bisect,copy,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from receipts import H,U,R,lock
import importlib.util
def module(name,path):
 spec=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
bf=module('bf_prepare',U/'map5bf'/'prepare.py')
st=bf.st;p=st.p;I,L,A,M=st.I,st.L,st.A,st.M
def put(out,raw,maps,q,sch,src,plan):
 data=sorted([x for x in raw if x[0]!=M]+maps,key=lambda x:(x[1],(I,L,A,M).index(x[0])))
 new=st.writebag(out,data,[I,L,A,M]);assert all(new[k]==q[k] for k in (I,L,A))
 assert new[M]['header_ns']==[x['source_ns'] for x in sch['observations']]
 for name,obj in [('schedule',sch),('source',src),('plan',plan),('expected-shared',{k:q[k] for k in (I,L)})]:p.write(out/(name+'.json'),obj)
 return new
def prefetch(seq,source,match,h,control,timing,out):
 campus=seq=='campus_day_fwd_09'
 lock('map5BCR1-MAG4D-'+seq+'-prefetch',timing)
 lock('map5AU-MAG4D-campus09-M-restart' if campus else 'map5AQ-MAG4D-'+seq+'-M',control)
 if campus:st.prep('M-restart',source,match,h,out)
 else:st.ma.prep(seq,'M',source,match,h,out)
 q=p.read(out/'input.json');assert q==p.read(control/'arm/input.json')
 r=p.read(timing/'report.json');assert r['exact_previous_geometry'] and r['single_worker_actual_compute']
 raw=list(p.rows(out/'bag'));ticks=[(p.epoch(z),t) for n,t,z in raw if n==I];recs=[t for _,t in ticks]
 orig={p.epoch(z):z for n,t,z in raw if n==M};sch=p.read(out/'schedule.json');src=p.read(out/'source.json');plan=p.read(out/'plan.json')
 by={x['index']:x for x in p.read(timing/'rows.json')};mr={x['source_ns']:x for x in src['map_rows']};keep=[];maps=[];newrows=[];detail=[];events=collections.Counter()
 for x in sch['observations']:
  b=by[x['index']];t=x['source_ns'];assert b['accepted'] and b['state_ns']==t and np.max(abs(np.array(b['T_map_imu'])-np.array(x['T'])))<1e-7
  finish=max(x['delivery_ns'],b['virtual_finish_ns']);k=bisect.bisect_left(recs,finish);reason='after_tape_or_age_limit'
  if k<len(recs) and 0<=ticks[k][0]-t<=2_500_000_000 and recs[k]-t<=2_530_000_000 and recs[k]>plan['approval_delivery_ns']:
   delivery=recs[k];assert not keep or delivery>keep[-1]['delivery_ns']
   keep.append(dict(x,delivery_ns=delivery,original_source_ns=t,transported=False));maps.append((M,delivery,orig[t]));newrows.append(dict(mr[t],delivery_ns=delivery,original_source_ns=t,transported=False));reason='scheduled_original'
  events[reason]+=1;detail.append(dict(index=x['index'],source_ns=t,finish_ns=b['virtual_finish_ns'],reason=reason,delivery_ns=recs[k] if reason=='scheduled_original' else None))
 assert keep and len(keep)>=.95*len(orig)
 old=sch['observations'];sch['observations']=keep;sch['withheld']=[x for x in old if x['source_ns'] not in {y['source_ns'] for y in keep}];src['map_rows']=newrows
 center=(plan['approval_ns']+ticks[-1][0])//2
 plan.update(gap_start_ns=center-90*10**9,gap_end_ns=center+90*10**9,clean_map_count=len(keep),scheduled_indices=[x['index'] for x in keep],exact_original_map_CDR=True,cache_timing_composed=True,causal_fifo_timing_model=True,timing_dispositions=dict(events),historical_anchor_control=True,real_online_latency_certified=False)
 new=put(out,raw,maps,q,sch,src,plan);p.write(out/'timed-decisions.json',detail)
 # original message bytes exactly retained; only record time changed
 assert all(orig[p.epoch(z)]==z for n,t,z in p.rows(out/'bag') if n==M)
 bf.change(out,'M-prefetch-historical-lag4',4.,2.5,False)
def fault(arm,source,match,h,control,ay,out):
 bf.recover('M-restart-gap180',source,match,h,control,ay,out)
 q=p.read(out/'input.json');raw=list(p.rows(out/'bag'));sch=p.read(out/'schedule.json');src=p.read(out/'source.json');plan=p.read(out/'plan.json')
 assert arm in ('impulse','coherent');n=1 if arm=='impulse' else 8
 # First returning observation(s) after a real 180s map outage; no truth used.
 faultrows=[x for x in sch['observations'] if x['source_ns']>=plan['gap_end_ns']][:n];assert len(faultrows)==n
 targets={x['source_ns'] for x in faultrows};delta=np.array([4.,0.,0.]);new={}
 for x in sch['observations']:
  if x['source_ns'] not in targets:continue
  T=np.array(x['T']);T[:3,3]+=delta;x['T']=T.tolist();new[x['source_ns']]=st.old.cdr.encode(x['source_ns'],T[:3,3].tolist(),Rotation.from_matrix(T[:3,:3]).as_quat().tolist(),st.old.cdr.COV)
 for x in src['map_rows']:
  if x['source_ns'] in targets:x['record']['measurement']['position_m']=(np.array(x['record']['measurement']['position_m'])+delta).tolist()
 maps=[(M,t,new.get(p.epoch(z),z)) for k,t,z in raw if k==M]
 plan.update(arm='M-restart-gap180-'+arm+'-fault',fault_injection_only=True,fault_source_ns=sorted(targets),fault_delta_map_m=delta.tolist(),formal_accuracy=False,promotion=False)
 qq=put(out,raw,maps,q,sch,src,plan);assert qq[M]['header_ns']==q[M]['header_ns'] and qq[M]!=q[M]
def circle(arm,source,match,h,control,av,out):
 seq='circle_day_fwd_rev_02';lock('map5AV-MAG4D-circle02-'+arm,av)
 m=module('circle_coverage',U/'map5at'/'map_coverage.py');m.prep(arm,source,match,h,out)
 q=p.read(out/'input.json');assert q==p.read(av/'arm/input.json')
 p.write(out/'expected-shared.json',{k:q[k] for k in (I,L)})
 bf.change(out,arm+'-recovery-holdout',2.,.5,True)
if __name__=='__main__':
 mode,arm,*args=sys.argv[1:];f={'prefetch':prefetch,'fault':fault,'circle':circle}[mode];f(arm,*map(Path,args))
