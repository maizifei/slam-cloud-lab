"""Controlled historical/transport and map recovery preparations; keep sensor CDR."""
import sys,json,yaml,bisect
from pathlib import Path
from receipts import lock,H,U,R
sys.path.insert(0,str(U/'map5at'));import restart as st
p=st.p;ma=st.ma;I,L,A,M=st.I,st.L,st.A,st.M
# Avoid import collision with the new receipts module; timed's lock will use
# this turn's superset manifest, which contains and verifies its same inputs.
sys.path.insert(0,str(U/'map5ba'));import timed
sys.path.insert(0,str(U/'map5ax'));import coverage
def change(out,arm,lag,age,recovery):
 f=out/'adapter.yaml';cfg=yaml.safe_load(f.read_text());pr=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
 assert pr['map_anchor_mode']=='dataset_diagnostic' and not pr['enable_gnss']
 if age!=.5 or recovery:pr.update(dataset_diag_map_age_s=age,dataset_diag_map_recovery=recovery)
 f.write_text(yaml.safe_dump(cfg))
 f=out/'core.yaml';cfg=yaml.safe_load(f.read_text());pr=cfg['/rtk_hf_estimator']['ros__parameters']['graph_params'];assert pr['realTimeSmootherLag']==2.
 pr['realTimeSmootherLag']=lag;f.write_text(yaml.safe_dump(cfg))
 plan=p.read(out/'plan.json');plan.update(arm=arm,diagnostic_map_age_s=age,diagnostic_recovery=recovery,smoother_lag_s=lag,original_map_stamp_preserved=(arm=='M-historical-lag4'),formal_accuracy=False,promotion=False)
 p.write(out/'plan.json',plan);print(plan,flush=True)
def late(seq,mode,source,match,h,control,timing,bd,out):
 campus=seq=='campus_day_fwd_09';arc='map5BD-MAG4D-'+seq+'-M-timed-transport';lock(arc,bd);lock('map5AZ-MAG4D-'+seq+'-latency',timing)
 qbd=p.read(bd/'arm/input.json')
 if mode=='transport-lag4':
  timed.prep(seq,'transport',source,match,h,control,timing,out);assert qbd==p.read(out/'input.json')
  change(out,'M-transport-lag4',4.,.5,False);return
 assert mode=='historical-lag4'
 name='map5AU-MAG4D-campus09-M-restart' if campus else 'map5AQ-MAG4D-'+seq+'-M';lock(name,control)
 if campus:st.prep('M-restart',source,match,h,out)
 else:ma.prep(seq,'M',source,match,h,out)
 q=p.read(out/'input.json');assert q==p.read(control/'arm/input.json') and all(q[k]==qbd[k] for k in (I,L,A))
 sch=p.read(out/'schedule.json');src=p.read(out/'source.json');raw=list(p.rows(out/'bag'));orig={p.epoch(z):z for n,t,z in raw if n==M}
 bdsch=p.read(bd/'arm/schedule.json')['observations'];bds={x['index']:x for x in bdsch};az={x['index']:x for x in p.read(timing/'rows.json')};by={x['source_ns']:x for x in src['map_rows']}
 ticks=[(p.epoch(z),t) for n,t,z in raw if n==I];record={t:h for h,t in ticks};assert len(bds)==len(sch['observations'])==q[M]['count']
 maps=[];new=[];newr=[]
 for x in sch['observations']:
  t=x['source_ns'];b=bds[x['index']];z=az[x['index']];delivery=b['delivery_ns'];assert b['original_source_ns']==t and z['state_ns']==t and z['accepted']
  assert delivery>=z['virtual_finish_ns'] and delivery in record and 0<=record[delivery]-t<=2_500_000_000 and delivery-t<=2_530_000_000
  assert p.epoch(orig[t])==t
  new.append(dict(x,original_source_ns=t,delivery_ns=delivery,transported=False));maps.append((M,delivery,orig[t]));newr.append(dict(by[t],delivery_ns=delivery,original_source_ns=t,transported=False))
 assert [x[1] for x in maps]==[x['delivery_ns'] for x in bdsch]
 data=sorted([x for x in raw if x[0]!=M]+maps,key=lambda x:(x[1],(I,L,A,M).index(x[0])))
 newq=st.writebag(out,data,[I,L,A,M]);assert newq[M]['header_ns']==q[M]['header_ns'] and all(newq[k]==qbd[k] for k in (I,L,A))
 sch['observations']=new;src['map_rows']=newr;p.write(out/'schedule.json',sch);p.write(out/'source.json',src);p.write(out/'expected-shared.json',{k:q[k] for k in (I,L)})
 plan=p.read(out/'plan.json');center=(plan['approval_ns']+ticks[-1][0])//2
 plan.update(gap_start_ns=center-90*10**9,gap_end_ns=center+90*10**9,same_delivery_as_BD=True,exact_original_map_CDR=True,max_map_delivery_state_age_s=max((record[t]-p.epoch(z))*1e-9 for _,t,z in maps),max_map_delivery_record_age_s=max((t-p.epoch(z))*1e-9 for _,t,z in maps),historical_anchor_control=True)
 p.write(out/'plan.json',plan);change(out,'M-historical-lag4',4.,2.5,False)
def recover(arm,source,match,h,control,ay,out):
 name='map5AY-MAG4D-campus09-'+arm;lock(name,ay);coverage.prep(arm,source,match,h,control,out);assert p.read(out/'input.json')==p.read(ay/'arm/input.json')
 change(out,arm+'-recovery',2.,.5,True)
if __name__=='__main__':
 mode,*args=sys.argv[1:]
 if mode=='late':late(*args[:2],*map(Path,args[2:]))
 elif mode=='recovery':recover(args[0],*map(Path,args[1:]))
