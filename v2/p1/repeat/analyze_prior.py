"""A-R tail diagnosis and real-log parser preflight; never reinterpret artifact success as qualification."""
import json,sys,math,collections
from pathlib import Path
import numpy as np
from report import factor_compare,earliest_trajectory,readcsv,keyed,distribution,relative_delta
def analyze(root,dataset):
    a,b=[root/'pair'/k for k in ('legacy','shared')]
    qa,qb=[keyed(readcsv(p/'gnss_quality.csv')) for p in (a,b)]
    common=sorted(set(qa)&set(qb));assert common
    t0=common[0]/1000
    fields={}
    for c,tol in {'accepted':0,'reason':0,'state':0,'residual_m':1e-6,'nis_proxy':1e-5,'cov_age_s':1e-6,'lio_age_s':1e-6,'sigma_scale':1e-9,'sigma_x':1e-6,'sigma_y':1e-6,'sigma_z':1e-6,'bridge_error_m':1e-6}.items():
        if c not in qa[common[0]]:continue
        def diff(k):
            x,y=qa[k][c],qb[k][c]
            if x==y:return False
            try:u,v=float(x),float(y);return not(math.isfinite(u) and math.isfinite(v) and abs(u-v)<=tol)
            except ValueError:return True
        d=[k for k in common if diff(k)]
        fields[c]={'different_epochs':len(d),'first_relative_s':d[0]/1000-t0 if d else None,'a_first':qa[d[0]][c] if d else None,'b_first':qb[d[0]][c] if d else None}
    tail=[]
    for k in common:
        if qa[k]['accepted']!=qb[k]['accepted'] or qa[k]['accepted']!='1':continue
        values={c:[float(qa[k][c]),float(qb[k][c])] for c in ('sigma_x','sigma_y','sigma_z')}
        assert all(math.isfinite(v) and v>0 for pair in values.values() for v in pair)
        delta=max(relative_delta(*x) for x in values.values())
        if delta>.05:
            tail.append({'relative_s':k/1000-t0,'max_relative_delta':delta,'reason':[qa[k]['reason'],qb[k]['reason']],'state':[qa[k]['state'],qb[k]['state']],'sigmas':values})
    tail.sort(key=lambda x:x['max_relative_delta'],reverse=True)
    return {'dataset':dataset,'gate_common':len(common),'first_gate_utc':t0,'fields':fields,'sigma_tail_epochs_over_5pct':len(tail),'largest_tail_events':tail[:10],
        'association':factor_compare(a,b,'msn-de' if dataset=='rtk-slam' else dataset,t0),
        'trajectory':{n:earliest_trajectory(a,b,n,t0) for n in ('lio_local.tum','hf_local.tum','traj_online.txt')}}
def main(root,out):
    results={}
    for dataset in ('rtk-slam','msn-de','i2nav-robot'):
        try:results[dataset]=analyze(root/dataset,dataset)
        except Exception as e:results[dataset]={'error':f'{type(e).__name__}: {e}'}
    result={'experiment_id':'V2-P1-05-A-PRIOR-DIAG','datasets':results,'promotion':False,'scope':'P1-04 archived raw evidence; real-log parser validation, not a new repeatability trial'}
    out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result,indent=2,allow_nan=False))
    return 2 if any('error' in x for x in results.values()) else 0
if __name__=='__main__':sys.exit(main(Path(sys.argv[1]),Path(sys.argv[2])))
