"""Deterministic tests of the integrity gate independent of dataset results."""
import numpy as np
from e04_score import decision,classify,Temporal,catalog_ok
def T(x=0,z=0):
    p=np.eye(4);p[:3,3]=[x,0,z];return p
def row(case,p,wall=10,geo=1):
    return dict(case=case,map=case,T=p,geometry_accept=geo,release_ms=50,wall_ms=wall,overlap=.9,rmse_m=.10,rel_xyz_m=float(np.linalg.norm(p[:3,3])),rel_angle_deg=0)
m=dict(map_variants={k:dict(sha256=k) for k in ('clean','alias_floor','alias_repeat','no_overlap','shifted')})
f={'clean':row('clean',T()),'alias_floor':row('alias_floor',T(z=3.2)),'alias_repeat':row('alias_repeat',T(x=8)),
   'no_overlap':row('no_overlap',T(),geo=0),'shifted':row('shifted',T(x=.6))}
assert not catalog_ok({'hash':'abc'},{'hash':'def'})
for e in ('wrong_version','wrong_frame','shifted_hash','floor_known','repeat_known'):
    assert decision(e,f,m,0)[0] is not None and decision(e,f,m,1)[0] is None
for e in ('missing','no_overlap'):
    assert decision(e,f,m,0)[0] is None
for e in ('stale400','stale2200'):
    assert decision(e,f,m,1)[0] is not None and decision(e,f,m,2)[0] is None
for e in ('dual_floor','dual_repeat'):
    assert decision(e,f,m,2)[0] is not None and decision(e,f,m,3)[0] is None
    assert decision(e,f,m,3)[1]
for e in ('shifted_admitted','floor_admitted','repeat_admitted'):
    z,amb,*_=decision(e,f,m,3);assert z is not None and not amb and classify('D03',e,f,z,amb)['unsafe']
f['clean']['wall_ms']=200;assert decision('clean',f,m,2)[0] is not None
f['clean']['wall_ms']=200.001;assert decision('clean',f,m,2)[0] is None
g=Temporal()
assert [g.update(t,T(t),T(t))[0] for t in range(3)]==[False,False,True]
assert not g.update(2,T(2),T(2))[0] and not g.update(1,T(1),T(1))[0]
assert g.update(3,T(3),T(3))[0]
assert not g.update(4,T(4),T(12))[0] and not g.update(5,T(5),None)[0]
assert [g.update(t,T(t),T(t))[0] for t in range(6,9)]==[False,False,True]
g=Temporal()
assert [g.update(t,T(t),T(t+8))[0] for t in range(3)]==[False,False,True] # no external anchor; impossible to disambiguate
assert not g.update(3,T(3),T(3))[0] # poisoned anchor
g=Temporal();assert not g.update(0,T(),T())[0] and not g.update(2,T(2),T(2))[0] and not g.update(3,T(3),T(3))[0]
print('E04 unit tests passed')
