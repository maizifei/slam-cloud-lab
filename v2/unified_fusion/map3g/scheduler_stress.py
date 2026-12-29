"""Synthetic fault observability on an exact archived callback trace.
Not real GNSS failure ground truth; not HF factors or graph replay.
"""
import json,sys,math,copy,collections
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3d'))
from scheduler import Scheduler
def read(p):return json.loads(p.read_text())
S=10**9
def change(data,t,start,case):
    x=copy.deepcopy(data);dt=(t-start)/S
    shift=0.
    if case=='constant-east-5m':shift=5.
    elif case=='step-east-3m' and 0<=dt<20:shift=3.
    elif case=='slow-ramp-east-0.1mps' and 0<=dt<35:shift=min(dt,20)*.1
    elif case=='invalid-covariance' and 0<=dt<20:x['covariance'][0]=4.
    elif case=='missing-fixes' and 0<=dt<20:return None
    if shift:
        lat,lon,h=x['lat_lon_h'];a=math.radians(lat);N=6378137/math.sqrt(1-6.6943799901413165e-3*math.sin(a)**2)
        x['lat_lon_h'][1]+=math.degrees(shift/((N+h)*math.cos(a)))
    return x
def equivalent(a,b):
    # Source epochs, booleans, strings and discrete decisions EXACT. Only
    # floating geometric arithmetic receives a 1e-8 numerical tolerance.
    if isinstance(a,dict):return isinstance(b,dict) and a.keys()==b.keys() and all(equivalent(a[k],b[k]) for k in a)
    if isinstance(a,list):return isinstance(b,list) and len(a)==len(b) and all(equivalent(x,y) for x,y in zip(a,b))
    if isinstance(a,float):return isinstance(b,(float,int)) and abs(a-b)<=1e-8
    return a==b
def replay(log,g,A,start,case,mode='watchdog-balanced-52'):
    q=Scheduler(mode,g,A);dec={}
    for e in log:
        t=e['source_ns']
        if e['kind']=='gnss':
            x=change(e['data'],t,start,case)
            if x is not None:q.gnss(t,x)
        elif e['kind']=='lio':q.lio(t,np.array(e['T_lio_imu']))
        else:
            assert e['kind']=='decision';a=q.decide(t)
            if case=='baseline':assert equivalent(a,e['decision']),(t,a,e['decision'])
            dec[t]=a
    return dec
def stat(r):
    return dict(n=len(r),attempts=sum(x['attempt'] for x in r),skips=sum(not x['attempt'] for x in r),reasons=dict(collections.Counter(x['reason'] for x in r)))
def run(arm,other,out):
    log=[json.loads(l) for l in (arm/'run/scheduler.jsonl').open()]
    geo=read(arm/'georef.json');A=np.array(read(U/'map1c2b/B1_CI_REPORT.json')['T_map_recorded_lio'])
    b=replay(log,geo,A,0,'baseline');assert len(b)==562
    otherlog=[json.loads(l) for l in (other/'run/scheduler.jsonl').open()]
    otherdec=replay(otherlog,read(other/'georef.json'),A,0,'baseline','watchdog-balanced-26')
    assert len(otherdec)==len(b) and list(otherdec)==list(b)
    # Real callback order can differ slightly across runners; the scheduling
    # decision and reason must still agree for all source epochs.
    assert all((otherdec[t]['attempt'],otherdec[t]['reason'])==(b[t]['attempt'],b[t]['reason']) for t in b)
    start=min(t for t,x in b.items() if x['reason']=='healthy_skip')+10*S
    # Artificial stress window defined from callback-health timeline only.
    out.mkdir(parents=True,exist_ok=True);res={}
    for case in ('baseline','constant-east-5m','step-east-3m','slow-ramp-east-0.1mps','invalid-covariance','missing-fixes'):
        d=replay(log,geo,A,start,case)
        res[case]=dict(all=stat(list(d.values())),
          onset_0_4s=stat([v for t,v in d.items() if start<=t<start+4*S]),
          sustained_4_20s=stat([v for t,v in d.items() if start+4*S<=t<start+20*S]),
          changed_decisions=sum((d[t]['attempt'],d[t]['reason'])!=(b[t]['attempt'],b[t]['reason']) for t in b))
    z=dict(stage='Map-3-G4-synthetic-scheduler-fault-observability',synthetic_only=True,archive_trace_decisions_reproduced=True,geometric_float_tolerance=1e-8,
        cross_geometry_attempt_and_reason_equal=True,synthetic_fault_start_ns=start,results=res,
        graph_replayed=False,gnss_factor_filtering=False,real_failure_detection_rate_not_measured=True,
        no_query_truth=True,promotion=False)
    (out/'report.json').write_text(json.dumps(z,indent=2,allow_nan=False)+'\n');print(json.dumps(z,indent=2))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
