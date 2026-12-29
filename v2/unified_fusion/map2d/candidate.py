"""Map-2-C2 experimental, frozen normal models; no change to original matcher."""
import sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;U=HERE.parent
sys.path.insert(0,str(U/'map2c'))
from normal import Variant
from geometry import g,estimate,support,delta
BASE=g.Map
POLICIES=('K6','K12-K6-guard','MS12-6')
class MultiScale(BASE):
    def __init__(self,base,fine):
        # Map-only, per-point choice computed once, before any query cloud arrives.
        # Prefer robust k=12 where qualified; only fill invalid normals by k=6.
        # One normal per map point, no duplicate residuals or relaxed cutoffs.
        self.x=base.x;self.k=base.k
        fallback=(~base.ok)&fine.ok
        self.ok=base.ok|fine.ok;self.n=base.n.copy();self.center=base.center.copy()
        self.n[fallback]=fine.n[fallback];self.center[fallback]=fine.center[fallback]
        self.map_stats=dict(k12_valid=int(base.ok.sum()),k6_valid=int(fine.ok.sum()),
            k6_only=int(fallback.sum()),valid=int(self.ok.sum()),points=len(self.x))
        assert self.ok.sum()==base.ok.sum()+fallback.sum()
class Models:
    def __init__(self,path,policy):
        assert policy in POLICIES;self.policy=policy
        self.base=BASE(path);self.fine=Variant(self.base,6)
        self.model=MultiScale(self.base,self.fine) if policy=='MS12-6' else self.fine
    def stats(self):
        return dict(policy=self.policy,base_valid=int(self.base.ok.sum()),fine_valid=int(self.fine.ok.sum()),
            selected_map_model=self.model.map_stats)
def split(m,raw,seed):
    x=g.ds(raw);mask=np.floor(x).astype(np.int64).sum(axis=1)%2==0
    a,sa=estimate(m,x[mask],seed);b,sb=estimate(m,x[~mask],seed)
    out=dict(split_a_reason=sa['reason'],split_b_reason=sb['reason'],passed=False)
    if a is None or b is None:return out
    ab=support(m,x[~mask],a);ba=support(m,x[mask],b);d=delta(a,b)
    out.update(disagreement=d,cross_heldout_a=ab,cross_heldout_b=ba,
        passed=bool(d['position_m']<=.1 and d['rotation_deg']<=2 and
            all(v['full_rank'] and v['plane_fraction']>=.4 and v['plane_rms_m']<=.15 for v in (ab,ba))))
    return out
def solve(models,raw,seed):
    policy=models.policy
    if policy!='K12-K6-guard':
        T,s=estimate(models.model,raw,seed)
        return T,dict(s,policy=policy,route=policy)
    T,s=estimate(models.base,raw,seed)
    # Never bypass a rank, residual, innovation or convergence rejection.
    # Original k12 support gate remains; only support-rejects can try k6.
    if T is not None or s['reason']!='support':
        return T,dict(s,policy=policy,route='K12',primary_reason=s['reason'])
    T2,s2=estimate(models.fine,raw,seed)
    extra=dict(policy=policy,route='K6-fallback',primary_reason='support',primary_geometry=s)
    if T2 is None:return None,dict(s2,**extra)
    checked=split(models.fine,raw,seed)
    if not checked['passed']:
        return None,{**s2,**extra,'split':checked,'reason':'split_reject'}
    return T2,dict(s2,**extra,split=checked)
