"""Conservative multiscale fallback; original K12 gates and accepted poses retained."""
import sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2d'))
from candidate import Models,solve,split,g,estimate,delta,POLICIES
POLICY='K12-MS-guard'
ALL=(*POLICIES,POLICY)
class GuardModels(Models):
    def __init__(self,path):
        super().__init__(path,'MS12-6');self.policy=POLICY
def solve_guard(m,raw,seed):
    T,s=estimate(m.base,raw,seed)
    # Never bypass any primary rank/residual/seed-correction/convergence reject.
    # Do not replace already admitted K12 poses.
    if T is not None or s['reason']!='support':
        return T,dict(s,policy=POLICY,route='K12',primary_reason=s['reason'])
    S,v=estimate(m.model,raw,seed)
    extra=dict(policy=POLICY,route='MS-fallback',primary_reason='support',primary_geometry=s)
    if S is None:return None,dict(v,**extra)
    c=split(m.model,raw,seed)
    if not c['passed']:return None,{**v,**extra,'split':c,'reason':'split_reject'}
    return S,dict(v,**extra,split=c)
