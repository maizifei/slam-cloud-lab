"""Real HF strict deadline vs causal delayed-pose propagation diagnostic.
The historical approved anchor is frozen; derived transport observations share LIO
information and their nominal covariance is not independently calibrated.
"""
import sys,bisect,collections,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from receipts import lock,H,U,R
sys.path.insert(0,str(U/'map5at'));import restart as st
ma=st.ma;p=st.p;I,L,A,M=st.I,st.L,st.A,st.M
def prep(seq,mode,source,match,h,control,timing,out):
 assert mode in ('strict','transport')
 campus=seq=='campus_day_fwd_09';name='map5AU-MAG4D-campus09-M-restart' if campus else 'map5AQ-MAG4D-'+seq+'-M'
 lock(name,control);lock('map5AZ-MAG4D-'+seq+'-latency',timing)
 if campus:st.prep('M-restart',source,match,h,out)
 else:ma.prep(seq,'M',source,match,h,out)
 q=p.read(out/'input.json');assert q==p.read(control/'arm/input.json')
 plan=p.read(out/'plan.json');sch=p.read(out/'schedule.json');src=p.read(out/'source.json')
 az={x['index']:x for x in p.read(timing/'rows.json')};tr=p.read(timing/'report.json');assert tr['stage']=='completed' and tr['single_worker_actual_compute']
 raw=list(p.rows(out/'bag'));ticks=[(p.epoch(z),t) for n,t,z in raw if n==I];records=[x[1] for x in ticks];lio=[(p.epoch(z),t) for n,t,z in raw if n==L];lrecs=[x[1] for x in lio]
 original={p.epoch(z):z for n,t,z in raw if n==M}
 srcrows={x['source_ns']:x for x in src['map_rows']};poses={}
 for line in (source/'native/lio-ns.txt').read_text().splitlines():
  a=line.split();ns=int(a[0]);v=np.array(a[1:],float);T=np.eye(4);T[:3,3]=v[:3];T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();poses[ns]=T
 assert all(t in poses for t,_ in lio)
 keep=[];reason=collections.Counter();details=[];newrows=[];maps=[]
 for x in sch['observations']:
  a=az.get(x['index']);t=x['source_ns'];delivery=None;why='not_geometry_accepted';nt=t;Z=np.array(x['T']);b=original[t]
  if a and a.get('accepted'):
   assert a['state_ns']==t and np.max(abs(np.array(a['T_map_imu'])-Z))<1e-7
   finish=max(x['delivery_ns'],a['virtual_finish_ns']);k=bisect.bisect_left(records,finish);why='outside_frozen_deadline'
   if k<len(ticks) and t<=ticks[k][0]<=t+400_000_000 and records[k]<=t+430_000_000 and records[k]>plan['approval_delivery_ns']:
    delivery=records[k];why='scheduled_original'
   elif mode=='transport':
    j=bisect.bisect_right(lrecs,finish)-1
    if j>=0 and k<len(ticks):
     ns,lr=lio[j]
     if t<ns<=t+2_500_000_000 and lr<=finish and ns<=ticks[k][0]<=ns+400_000_000 and records[k]<=ns+430_000_000 and records[k]>plan['approval_delivery_ns'] and (not keep or ns>keep[-1]['source_ns']):
      nt=ns;delivery=records[k];Z=Z@np.linalg.inv(poses[t])@poses[ns]
      pos=Z[:3,3].tolist();ori=Rotation.from_matrix(Z[:3,:3]).as_quat().tolist();b=st.old.cdr.encode(nt,pos,ori,st.old.cdr.COV);assert p.epoch(b)==nt;why='transported_using_arrived_LIO'
   if delivery is not None:
    assert not keep or (nt>keep[-1]['source_ns'] and delivery>keep[-1]['delivery_ns'])
    keep.append(dict(x,source_ns=nt,original_source_ns=t,delivery_ns=delivery,T=Z.tolist(),transported=nt!=t));maps.append((M,delivery,b))
    row=dict(srcrows[t],source_ns=nt,delivery_ns=delivery,original_source_ns=t,transported=nt!=t)
    if nt!=t:row['record']=dict(measurement=dict(position_m=pos,orientation_xyzw=ori))
    newrows.append(row)
  reason[why]+=1;details.append(dict(index=x['index'],original_source_ns=t,derived_source_ns=nt if delivery is not None else None,compute_finish_ns=a.get('virtual_finish_ns') if a else None,delivery_ns=delivery,reason=why))
 assert keep and (mode!='strict' or len(keep)<len(sch['observations']))
 data=[(n,t,z) for n,t,z in raw if n!=M]+maps;data.sort(key=lambda x:(x[1],(I,L,A,M).index(x[0])))
 new=st.writebag(out,data,[I,L,A,M]);assert all(new[k]==q[k] for k in (I,L,A))
 assert new[M]['header_ns']==[x['source_ns'] for x in keep]
 p.write(out/'expected-shared.json',{k:q[k] for k in (I,L)})
 allowed={x['index'] for x in keep};sch.update(observations=keep,withheld=[x for x in sch['observations'] if x['index'] not in allowed]);p.write(out/'schedule.json',sch)
 src['map_rows']=newrows;p.write(out/'source.json',src)
 center=(plan['approval_ns']+ticks[-1][0])//2
 plan.update(arm='M-timed430' if mode=='strict' else 'M-timed-transport',clean_map_count=len(keep),scheduled_indices=[x['index'] for x in keep],gap_start_ns=center-90*10**9,gap_end_ns=center+90*10**9,removed_map_observations=q[M]['count']-len(keep),timed_dispositions=dict(reason),historical_anchor_control=True,anchor_compute_finish_ns=az[sch['anchor']['index']]['virtual_finish_ns'],same_original_CDR_for_nontransported=True,transport_uses_only_arrived_LIO=True,transport_covariance_not_independent_or_calibrated=True,real_online_latency_certified=False)
 p.write(out/'plan.json',plan);p.write(out/'timed-decisions.json',details);print(plan,flush=True)
if __name__=='__main__':prep(*sys.argv[1:3],*map(Path,sys.argv[3:]))
