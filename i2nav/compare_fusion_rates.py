#!/usr/bin/env python3
"""Compare raw trajectories at common timestamps, without fitting away rate effects."""
import pathlib,json,numpy as np
out=pathlib.Path('evidence07d_compare');out.mkdir(exist_ok=True)
roots=[pathlib.Path('rate1'),pathlib.Path('rate2')]
def pick(root,name):
    a=list(root.rglob(name))
    assert len(a)==1,(root,name,a)
    return a[0]
def read(root,name):
    a=np.loadtxt(pick(root,name),ndmin=2)
    assert a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    return a
def result(a,b):
    t=a[:,0]
    idx=np.searchsorted(b[:,0],t,side='left')
    safe=np.clip(idx,1,len(b)-1)
    exact=(idx<len(b))&(b[np.minimum(idx,len(b)-1),0]==t)
    bracket=(idx>0)&(idx<len(b))&((b[safe,0]-b[safe-1,0])<=.2)
    ok=exact|bracket
    assert ok.sum()>=100
    p=np.column_stack([np.interp(t[ok],b[:,0],b[:,i]) for i in range(1,4)])
    e=p-a[ok,1:4]
    n=np.linalg.norm(e,axis=1)
    return {'common_1x_samples':int(ok.sum()),'overlap_fraction':float(ok.mean()),'exact_timestamp_pairs':int(exact.sum()),'span_s':float(t[ok][-1]-t[ok][0]),'rmse_m':float(np.sqrt(np.mean(n*n))),'horizontal_rmse_m':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2))),'p95_m':float(np.percentile(n,95)),'max_m':float(n.max())}
res={}
for name in ('lio_local.tum','hf_local.tum','traj_online.txt'):
    res[name]=result(read(roots[0],name),read(roots[1],name))
origins=[json.loads(pick(r,'enu_origin.json').read_text()) for r in roots]
res['same_gnss_origin']=bool(np.allclose(origins[0],origins[1],rtol=0.,atol=1e-9))
res['method']='Raw exported positions; no rigid alignment; interpolate rate2 at rate1 timestamps only within <=0.2 s bracketing gap, or exact match. Global delta is interpretable only for same GNSS origin; local delta includes initialization differences.'
for i,r in enumerate(roots):
    res['rate'+str(i+1)]={n:json.loads(pick(r,n+'.json').read_text()) for n in ('runtime','fusion_summary','gates','accuracy')}
(out/'rate_comparison.json').write_text(json.dumps(res,indent=2,allow_nan=False)+'\n')
print('RATE_COMPARISON',json.dumps({k:v for k,v in res.items() if k not in ('rate1','rate2')},allow_nan=False),flush=True)
