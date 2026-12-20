"""Diagnose first closed-loop divergence from the original A raw artifact."""
import csv, collections, json, math, sys
from pathlib import Path
import numpy as np

root=Path(sys.argv[1]);out=Path(sys.argv[2])
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def keyed(rows):
    d={round(float(x['timestamp'])*1000):x for x in rows}
    assert len(d)==len(rows)
    return d
a,b=[root/x for x in ('legacy','shared')]
qa,qb=[keyed(read(x/'gnss_quality.csv')) for x in (a,b)]
common=sorted(set(qa)&set(qb));assert common
t0=common[0]
def dt(k):return (k-t0)/1000
def different(k,col,tol):
    x,y=qa[k][col],qb[k][col]
    try:
        x,y=float(x),float(y)
        if x==y:return False
        return not (math.isfinite(x) and math.isfinite(y) and abs(x-y)<=tol)
    except ValueError:return x!=y
cols={'accepted':0,'reason':0,'state':0,'sigma_scale':1e-9,'residual_m':1e-6,'nis_proxy':1e-5,'cov_valid':0,'cov_age_s':1e-6,'lio_age_s':1e-6,'bridge_error_m':1e-6,'bridge_limit_m':1e-6,'relative_error_m':1e-6,'sigma_x':1e-6,'sigma_y':1e-6,'sigma_z':1e-6}
fields={}
for col,tol in cols.items():
    dif=[k for k in common if different(k,col,tol)]
    fields[col]={'different_epochs':len(dif),'first_relative_s':dt(dif[0]) if dif else None,'legacy_first':qa[dif[0]][col] if dif else None,'shared_first':qb[dif[0]][col] if dif else None}
transitions=collections.Counter((qa[k]['reason'],qb[k]['reason']) for k in common if qa[k]['reason']!=qb[k]['reason'])
# Find trajectory discrepancy prior to any gate logging. Same-time direct difference, no alignment.
def traj_diff(n):
    x,y=[np.loadtxt(p/n,ndmin=2) for p in (a,b)]
    i=np.searchsorted(y[:,0],x[:,0]);valid=i<len(y)
    i=i[valid];z=x[valid]
    matched=np.abs(y[i,0]-z[:,0])<1e-5
    t=z[matched,0];d=np.linalg.norm(z[matched,1:4]-y[i[matched],1:4],axis=1)
    assert len(t)>10
    d0=np.flatnonzero(d>1e-5);d1=np.flatnonzero(d>.01)
    return {'matched':len(t),'first_over_10um_relative_s':float(t[d0[0]]-t0/1000) if len(d0) else None,'first_over_1cm_relative_s':float(t[d1[0]]-t0/1000) if len(d1) else None,'peak_before_first_gate_m':float(d[t<t0/1000].max()) if np.any(t<t0/1000) else None,'rms_m':float(np.sqrt(np.mean(d*d)))}
report={'experiment_id':'V2-P1-04-I2-DIAG','source_pair':'V2-P1-04-A','common_gate_epochs':len(common),'first_gate_relative_s_zero':True,'diff_fields':fields,'reason_transitions':[{'legacy':u,'shared':v,'count':c} for (u,v),c in transitions.most_common()],'trajectory':{n:traj_diff(n) for n in ('lio_local.tum','hf_local.tum','traj_online.txt')},'conclusion_scope':'Closed-loop differences do not alone establish a change in Gate semantics. The exact B2 feed-forward test passed. Same-version repeat at the same rate is needed to bound runtime variation; no promotion.'}
out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2,allow_nan=False))
