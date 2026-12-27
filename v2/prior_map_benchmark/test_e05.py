"""Test protocol separation and perturbation envelope without any dataset."""
from e05_bounded import S,seed,err,tasks
import numpy as np
ref=[0.,0.,0.,0.,0.,0.,1.]
for level in S['levels']:
    for i in range(32):
        a,b=seed(ref,i,level,0),seed(ref,i,level,1)
        assert len(a)==7 and np.allclose(np.array(a[:3]),-np.array(b[:3]))
        for s in (a,b):
            d,r=err(s,ref)
            assert abs(d-np.hypot(level['xy_m'],level['z_m']))<1e-10
            assert d<level['bound_m'] and 0<r<level['bound_deg']
frames=[dict(rank=i,ns=str(i),split='reserve' if i%4==3 else 'screen') for i in range(32)]
refs={str(i):[i,0,0,0,0,0,1] for i in range(32)}
q=list(tasks(dict(frames=frames),refs));assert len(q)==256
assert len({(x[0]['ns'],x[1]) for x in q})==256
for f,c,scope,s,b in q:
    if scope=='wrong_anchor':
        assert b is None and s==refs[str((f['rank']+16)%32)]
    else:assert b is not None
print('E05 protocol and SE3 uncertainty tests passed')
