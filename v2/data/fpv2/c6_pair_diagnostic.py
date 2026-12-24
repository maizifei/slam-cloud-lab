import pathlib,json,sys
import numpy as np
from reference_audit import parse_tum
P=pathlib.Path
def rms(x):return float(np.sqrt(np.mean(np.sum(x*x,axis=1))))
def fit(a,b):
    u,_,v=np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)))
    D=np.eye(3);D[-1,-1]=np.linalg.det(u@v)
    R=u@D@v
    return R,b.mean(0)-a.mean(0)@R
results={}
for d in sorted(P('prior').glob('*/c6-replay')):
    q=json.loads((d/'qualification.json').read_text())
    ta,a=parse_tum((d/'max_start/trajectory.tum').read_bytes())
    tb,b=parse_tum((d/'max_end/trajectory.tum').read_bytes())
    idx=np.searchsorted(tb,ta);idx=np.clip(idx,1,len(tb)-1)
    valid=(ta>=tb[0])&(ta<=tb[-1])&(tb[idx]-tb[idx-1]<=250000000)
    t=ta[valid];x=a[valid];i=idx[valid]
    y=b[i-1]+((t-tb[i-1])/(tb[i]-tb[i-1]))[:,None]*(b[i]-b[i-1])
    R,T=fit(x,y);z=x@R+T
    r=dict(samples=len(t),translation_only_rms_m=rms((x-x[0])-(y-y[0])),se3_rms_m=rms(z-y),rotation_deg=float(np.degrees(np.arccos(np.clip((np.trace(R)-1)/2,-1,1)))),runtime_pass={k:v['runtime_pass'] for k,v in q['arms'].items()},rpe={})
    for sec in (1,10):
        j=np.searchsorted(t,t+sec*10**9);k=np.where(j<len(t))[0];j=j[k];ok=np.abs(t[j]-t[k]-sec*10**9)<=150000000;k=k[ok];j=j[ok]
        r['rpe'][str(sec)]=dict(samples=len(k),position_increment_rms_m=rms((z[j]-z[k])-(y[j]-y[k])) if len(k) else None)
    r['gaps']={name:[dict(start_ns=int(ts[i]),end_ns=int(ts[i+1]),duration_s=float(dt/1e9)) for i,dt in enumerate(np.diff(ts)) if dt>1000000000] for name,ts in [('max_start',ta),('max_end',tb)]}
    results[q['sequence']]=r
    print(json.dumps({q['sequence']:r}))
assert len(results)==6
P('c6-e2a.json').write_text(json.dumps(dict(scope='paired trajectory diagnostic only; no independent truth; failed arms retained',sequences=results),indent=2))
