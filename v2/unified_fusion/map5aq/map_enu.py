"""Independent source map/ENU alignment diagnostic. No joint fusion admission."""
import sys,json
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5am'));import source_audit as sa
R=sa.R;tape=sa.tape
def lock(name,path):
 z=R.read(H/'INPUT_LOCK.json')[name];R.meta(z);R.tree(z,path)
def run(seq,native,match,out):
 out.mkdir(parents=True,exist_ok=True);lock('map5AJ-MAG4D-'+seq+'-native-LIO',native);lock('map5AN-MAG4D-'+seq+'-motion-match',match)
 r=R.read(match/'report.json');assert r['stage']=='completed' and r['after_anchor_reference_not_used_for_seeds']
 _,gnss,_,dec=tape.load_plan('MAG4D',seq,'G-raw',native)
 obs=[]
 for _,rec,b in gnss:
  t,st,lla,C,good,sig=tape.fix(b)
  if good:obs.append((t,lla,sig))
 tt=np.array([v[0] for v in obs],np.int64);g=sa.enu(np.array([v[1] for v in obs]));sg=np.array([v[2] for v in obs])
 pairs=[]
 for x in R.read(match/'rows.json'):
  z=x.get('feedback',{});a=x['association']
  if not z.get('accepted') or not z.get('independent_split',{}).get('passed'):continue
  t=a['state_ns'];j=int(np.searchsorted(tt,t))
  if j==0 or j==len(tt) or max(t-int(tt[j-1]),int(tt[j])-t)>1250000000:continue
  f=(t-int(tt[j-1]))/int(tt[j]-tt[j-1]);p=np.array(z['T_output_map_imu'])[:3,3];v=(1-f)*g[j-1]+f*g[j];sigma=np.maximum(sg[j-1],sg[j])
  pairs.append(dict(epoch_ns=t,map_pos=p.tolist(),enu_pos=v.tolist(),reported_sigma=sigma.tolist(),bracket_max_ns=max(t-int(tt[j-1]),int(tt[j])-t)))
 assert len(pairs)>30;ts=np.array([x['epoch_ns'] for x in pairs],np.int64);t=(ts-ts[0])*1e-9;p=np.array([x['map_pos'] for x in pairs]);v=np.array([x['enu_pos'] for x in pairs]);s=np.array([x['reported_sigma'] for x in pairs])
 q=dict(stage='completed',sequence=seq,source_map=r['source_map_path'],query=r['query_source_path'],source_pairs=len(pairs),first_map_pair_ns=int(ts[0]),source_only_map_GNSS_fit=True,reference_assisted_upstream_anchor=True,no_reference_used_in_fit_or_test=True,not_independent_calibration=True,pose_origin_clock_lever_uncertified=True,joint_admission=False,promotion=False,profiles={})
 for label,keep in [('all',np.ones(len(ts),bool)),('sigma_le_5m',np.max(s,axis=1)<=5),('sigma_le_3m',np.max(s,axis=1)<=3)]:
  train=keep&(t<120);test=keep&(t>=120);span=float(np.max(np.linalg.norm(p[train,:2]-p[train,:2][0],axis=1))) if train.any() else 0.
  d=dict(train_n=int(sum(train)),test_n=int(sum(test)),train_span_m=span,train_window_s=120)
  if sum(train)>=15 and sum(test)>=20 and span>=20:
   A,b,yaw=sa.fit(p[train],v[train]);e=p@A.T+b-v
   d.update(yaw_deg=yaw,T_map_to_ENU_R=A.tolist(),T_map_to_ENU_t=b.tolist(),train=sa.metric(e[train]),heldout=sa.metric(e[test]),preliminary_residual_gate=bool(sa.metric(e[train])['horizontal_rms_m']<=2 and sa.metric(e[test])['horizontal_rms_m']<=3))
  else:d.update(reason='insufficient early support or excitation',preliminary_residual_gate=False)
  q['profiles'][label]=d
 R.write(out/'report.json',q);R.write(out/'pairs.json',pairs);print(json.dumps(q),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
