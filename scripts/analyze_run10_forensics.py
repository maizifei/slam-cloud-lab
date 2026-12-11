"""Offline Run10-A forensics; requires numpy, pandas, scipy. Input is extracted evidence/run10. No online tuning or GT input to fusion."""
import json, pathlib, sys, numpy as np,pandas as pd
from scipy.spatial.transform import Rotation,Slerp
ROOT=pathlib.Path(sys.argv[1]) if len(sys.argv)>1 else pathlib.Path('evidence/run10')
variants=['tilt_hold','tilt_hold_innovation','tilt_hold_recovery']
def load(seq,v,rate=1):
 d=ROOT/seq/f'{v}_rate{rate}'
 m=json.loads((d/'run10_metrics.json').read_text())
 t0=m['checkpoints'][0]['t']-m['checkpoints'][0]['t_relative_s']
 a=pd.read_csv(d/'reference_alignment.csv'); l=np.loadtxt(d/'lio_local.tum'); p=np.loadtxt(d/'traj_online.txt')
 e=np.loadtxt(d/'heading_alignment.txt',skiprows=1)
 b=np.loadtxt(d/'hf_optimized.tum')
 g=pd.read_csv(d/'gnss_quality.csv'); events=pd.read_csv(d/'anchor_events.csv')
 for f in (a,g,events):f['t']=f.timestamp-t0
 a['rt']=a.report_timestamp-t0
 return d,m,t0,a,l,p,e,b,g,events
def interp(a,t): return np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in range(1,4)])
def decom(x,t):
 d,m,t0,a,l,p,e,b,g,events=x
 ts=t+t0
 pos=interp(l,ts)+Slerp(l[:,0],Rotation.from_quat(l[:,4:]))(ts).apply([-.073,-.023,-.172])
 i=np.clip(np.searchsorted(a.report_timestamp,ts,side='right')-1,0,len(a)-1)
 aa=a.iloc[i]
 rot=Rotation.from_quat(aa[['qx','qy','qz','qw']].values)
 r=rot.apply(pos)[:,2]; z=aa.tz.to_numpy(); enu=e[2,3]
 out=interp(p,ts)[:,2]
 return np.column_stack([out, r,z,np.full(len(t),enu),out-r-z-enu,rot.as_euler('xyz',degrees=True)[:,:2]])
def contiguous(frame):
 r=frame[frame.accepted==0].copy()
 # contiguous samples in raw eligible stream, split at accepted row or time>0.25
 if r.empty:return []
 groups=(r.index.to_series().diff().ne(1)|r.t.diff().gt(.25)).cumsum()
 return [(x.t.iloc[0],x.t.iloc[-1],len(x),dict(x.reason.value_counts())) for _,x in r.groupby(groups)]
for seq in ['construction_seq2','stadtgarten_seq1']:
 xs=[load(seq,v) for v in variants]; m=xs[0][1]
 print('\n====',seq,'t0',xs[0][2])
 print('gaps',[(round(g['start_s'],1),round(g['end_s'],1)) for g in m['gaps_min_5s']])
 if seq=='construction_seq2':
  for j,x in enumerate(xs):
   print('anchor events',j,x[-1][['t','event']].to_dict('records'))
   print('before gap nonpasses',x[-2].query('t<113 and reason!="innovation_pass"')[['t','reason','residual_m','nis_proxy']].to_string(index=False))
  t=np.array([24.5,40,70,90,100,107,109,110,111,112,113,130,200,300,400,500,570,573,575,580])
  vals=[decom(x,t) for x in xs]
  print('t C2-C0 z, rot, trans, init, residual; roll pitch diff deg')
  print(np.column_stack([t,(vals[2]-vals[0])[:,:5]*100,(vals[2]-vals[0])[:,5:]]).round(3))
  t=np.array([c['t_relative_s'] for c in m['checkpoints']])
  vals=[decom(x,t) for x in xs]; diff=vals[2]-vals[0]
  print('checkpoints')
  for j,c in enumerate(m['checkpoints']):
   print(c['id'],round(t[j],2),c['rtk_quality'],[round(x[1]['checkpoints'][j]['z']*100,2) for x in xs],(diff[j,:5]*100).round(2))
 else:
  for j,x in enumerate(xs[1:],1):
   print('case',j,'longest reject spans',sorted(contiguous(x[-2]),key=lambda a:a[1]-a[0],reverse=True)[:12])
  for g in m['gaps_min_5s']:
   k=m['gaps_min_5s'].index(g)
   print('gap',k+1,round(g['start_s'],1),round(g['end_s'],1))
   for j,x in enumerate(xs):
    gg=x[1]['gaps_min_5s'][k]['recovery_quality']; print(j, 'first submit/trusted/corr20/reasons',gg['first_submit_delay_s'],gg['first_trusted_delay_s'],gg['rtk_return_20s']['position_m']['max'],gg['quality_reason_20s'])
  print('largest C1 fixed errors')
  for j,c in enumerate(m['checkpoints']):
   if c['rtk_quality']=='fixed':
    e=[np.linalg.norm([x[1]['checkpoints'][j][k] for k in ['e','n','z']]) for x in xs]
    print(c['id'],round(c['t_relative_s'],2),np.round(e,3))
