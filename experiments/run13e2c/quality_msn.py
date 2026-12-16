"""Report actual GNSS factor submissions, quality decisions, Hold intervals and recovery latency.
No GNSS/GT residual labels are used to decide quality."""
import csv,json,collections,pathlib
import numpy as np
from scipy.spatial.transform import Rotation
B=pathlib.Path('evidence/run13b');O=pathlib.Path('evidence/run13e2c');O.mkdir(parents=True,exist_ok=True)
A=json.loads((B/'input_audit.json').read_text());start=A['bag_start_utc']
M=json.loads((B/'rtk_matches.json').read_text());eligible=sorted({x['rtk_utc'] for x in M if 0<=x['dt']<=.25 and x['q']==1 and x['cov_valid']})
gaps=[(a,b) for a,b in zip(eligible,eligible[1:]) if b-a>=5]
def rows(p):return list(csv.DictReader(p.open()))
def time(row):return float(row['timestamp'])
def number(x):return float(x) if x not in ('nan','inf','-inf','') else None
def first(seq,t):
 return float(seq[0]-t) if len(seq) else None
def jumps(h,a,b):
 m=(h[:,0]>=a)&(h[:,0]<=b);h=h[m]
 if len(h)<2:return None
 z=np.linalg.norm(np.diff(h[:,1:4],axis=0),axis=1);i=int(z.argmax())
 return dict(max_m=float(z[i]),time_s=float(h[i+1,0]-start),dt_s=float(h[i+1,0]-h[i,0]))
out={}
for v in ('C00','C10','C01','C11'):
 r=B/v
 q=rows(r/'gnss_quality.csv');hd=rows(r/'hold_decisions.csv');ev=rows(r/'events.csv')
 submitted=np.array(sorted({time(x) for x in ev if x['event']=='gnss_submitted'}))
 trusted=np.array(sorted({time(x) for x in q if x['state']=='trusted' and int(x['accepted'])==1}))
 hold=np.array([[time(x),int(x['hold'])] for x in hd])
 H=np.loadtxt(r/'traj_online.txt');local=np.loadtxt(r/'hf_odom.tum')
 H[:,1:4]+=Rotation.from_quat(H[:,4:8]).apply(np.array(A['antenna_in_imu'])-np.array(A['base_in_imu']))
 a0=float((r/'heading_alignment.txt').read_text().split()[0])
 episodes=[];active=None
 for t,h in hold:
  if h and active is None:active=t
  if not h and active is not None:
   episodes.append(dict(start_s=active-start,end_s=t-start,duration_s=t-active));active=None
 if active is not None:episodes.append(dict(start_s=active-start,end_s=None,duration_s=float(hold[-1,0]-active)))
 report=[]
 for a,b in gaps:
  if a<a0 or b>H[-1,0]:continue
  # Observe only until next natural loss, or 30 s, whichever comes first.
  later=[x for x,y in gaps if x>=b]
  stop=min(b+30,H[-1,0],min(later) if later else H[-1,0])
  post=[x for x in q if b<=time(x)<=stop]
  during=[x for x in q if a<time(x)<b]
  local_hold=hold[(hold[:,0]>=a)&(hold[:,0]<=stop)]
  entry=local_hold[local_hold[:,1]==1,0];exits=[]
  for p,n in zip(local_hold,local_hold[1:]):
   if p[1] and not n[1] and n[0]>=b:exits.append(n[0])
  item=dict(last_fixed_s=a-start,next_fixed_s=b-start,interfix_s=b-a,observation_after_return_s=stop-b,
    gnss_factors_inside_gap=int(np.sum((submitted>a)&(submitted<b))),
    first_submitted_delay_s=first(submitted[(submitted>=b)&(submitted<=stop)],b),
    first_trusted_delay_s=first(trusted[(trusted>=b)&(trusted<=stop)],b),
    observed_hold_in_gap=bool(np.any((hold[:,0]>a)&(hold[:,0]<b)&(hold[:,1]==1))),
    hold_exit_delay_s=first(exits,b),quality_decisions_after_return=dict(collections.Counter(x['reason'] for x in post)),
    global_step_10s=jumps(H,b-1,min(b+10,H[-1,0])),local_step_10s=jumps(local,b-1,min(b+10,local[-1,0])),
    recovery_decisions=[dict(t_after_return_s=time(x)-b,reason=x['reason'],state=x['state'],accepted=int(x['accepted']),residual_m=number(x['residual_m']),nis_proxy=number(x['nis_proxy']),sigma_scale=number(x['sigma_scale']),bridge_error_m=number(x['bridge_error_m']),bridge_limit_m=number(x['bridge_limit_m'])) for x in post])
  report.append(item)
 out[v]=dict(submitted_count=len(submitted),quality_rows=len(q),quality_reason_counts=dict(collections.Counter(x['reason'] for x in q)),accepted_quality_rows=sum(int(x['accepted']) for x in q),hold_episodes=episodes,hold_total_s=sum(x['duration_s'] for x in episodes),recovery_intervals=report)
(O/'quality_recovery_report.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
