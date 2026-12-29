"""Pure numeric-source preflight shared by Construction H/M bag builders.
Honor the archived LIO unit-quaternion qualification (2e-3), then serialize
unit quaternions explicitly. Never change the source timestamp or position.
"""
import bisect, hashlib, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'map0'))
from audit_construction import ck,fetch,LOCK,read,write,sha

def parse(p,n):
    rows=[z.split() for z in p.read_text().splitlines()]
    t=[int(z[0]) for z in rows];vals=np.array([[float(x) for x in z[1:]] for z in rows],dtype=np.float64)
    assert len(t)>0 and all(a<b for a,b in zip(t,t[1:])) and vals.shape==(len(t),n) and np.isfinite(vals).all()
    return t,vals

def normalize_lio(vals):
    assert vals.ndim==2 and vals.shape[1]==7 and len(vals)>0 and np.isfinite(vals).all()
    norms=np.linalg.norm(vals[:,3:],axis=1)
    err=abs(norms-1.)
    assert np.all(err<.002), 'outside historical LIO quaternion source qualification'
    z=vals.copy()
    z[:,3:]/=norms[:,None]
    assert np.array_equal(z[:,:3],vals[:,:3]) and np.max(abs(np.linalg.norm(z[:,3:],axis=1)-1))<1e-12
    # Positive normalization preserves sign, not an arbitrary sign flip.
    assert np.all(np.sum(z[:,3:]*vals[:,3:],axis=1)>0)
    return z,dict(archived_norm_tolerance=0.002,archived_norm_min=float(norms.min()),archived_norm_max=float(norms.max()),
        archived_abs_norm_error_max=float(err.max()),archived_abs_norm_error_p95=float(np.quantile(err,.95)),
        archived_rows_failing_prior_1e_5=int(np.sum(err>=1e-5)),normalized_rows=int(np.sum(np.any(z[:,3:]!=vals[:,3:],axis=1))),
        serialized_abs_norm_error_max=float(np.max(abs(np.linalg.norm(z[:,3:],axis=1)-1.))),
        normalized_lio_numeric_sha256=hashlib.sha256(z.astype('<f8').tobytes()).hexdigest(),
        translation_unchanged=True,orientation_rotation_unchanged=True)

def selftest():
    x=np.array([[1.,2.,3.,0.,0.,0.,-.9999],[4.,5.,6.,.6,.8,0.,0.]])
    y,q=normalize_lio(x)
    assert y[0,6]==-1 and q['translation_unchanged'] and q['archived_rows_failing_prior_1e_5']==1
    for bad in [0.,.99,float('nan'),float('inf')]:
        z=x.copy();z[0,6]=bad
        try: normalize_lio(z)
        except AssertionError: pass
        else: raise AssertionError('bad quaternion accepted')
    return True

def preflight(fixed):
    ck(fixed/'sensor/local.txt',LOCK['local_sha256']);ck(fixed/'sensor/imu.txt',LOCK['imu_tape_sha256'])
    i,iv=parse(fixed/'sensor/imu.txt',6);l,raw=parse(fixed/'sensor/local.txt',7)
    assert len(i)==119819 and len(l)==5867
    assert 8.<np.linalg.norm(iv[:200,:3],axis=1).mean()<12.
    lv,q=normalize_lio(raw)
    receipt=read(fixed/'sensor/live-receipt.json');boot=int(receipt['bootstrap_source_ns']);assert boot in l
    keep=[k for k,t in enumerate(l) if t+80_000_000<=i[-1]]
    dispatch=[i[bisect.bisect_left(i,l[k]+50_000_000)] for k in keep]
    assert len(keep)==len(dispatch)==len(l) and all(50_000_000<=d-l[k]<=63_000_000 for k,d in zip(keep,dispatch))
    q.update(imu_sha256=sha(fixed/'sensor/imu.txt'),lio_sha256=sha(fixed/'sensor/local.txt'),
        imu_count=len(i),lio_count=len(l),lio_replayed_count=len(keep),bootstrap_ns=boot,
        recorded_duration_s=(i[-1]-i[0])*1e-9,actual_lio_delivery_min_ns=min(d-l[k] for k,d in zip(keep,dispatch)),
        actual_lio_delivery_max_ns=max(d-l[k] for k,d in zip(keep,dispatch)),real_imu_tail_min_ns=min(i[-1]-l[k] for k in keep),
        stamps_unchanged=True,synthetic_tail=False,negative_selftest=selftest())
    return i,iv,l,lv,boot,keep,dispatch,q

if __name__=='__main__':
    root,out=map(Path,sys.argv[1:])
    *_,q=preflight(fetch('fixed',root));write(out,q);print(out.read_text())
