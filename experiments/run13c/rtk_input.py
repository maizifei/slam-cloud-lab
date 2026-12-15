"""Read published RTKLIB LLH solutions (.txt or .pos) without inventing GNSS quality.
Accept GPST/UTC only when declared in covariance header, convert to UNIX UTC.
"""
import datetime as dt, math
import numpy as np
GPS0=315964800
def parse(path):
    lines=path.read_text().splitlines()
    headers=[l for l in lines[:100] if all(k in l.lower() for k in ('sdn','sde','sdu'))]
    assert headers, f'RTKLIB ENU covariance column header missing: {path.name}'
    header=headers[-1].lower()
    assert all(k in header for k in ('latitude','longitude','height')),f'not LLH: {headers[-1]}'
    scale='GPST' if 'gpst' in header else 'UTC' if 'utc' in header else None
    assert scale is not None,f'undeclared time scale: {headers[-1]}'
    out=[]
    for line in lines:
        if not line.strip() or line.lstrip().startswith('%'):continue
        f=line.split()
        assert len(f)>=15,f'unexpected RTKLIB data column count: {len(f)}'
        if '/' in f[0]:
            v=' '.join(f[:2]);t=dt.datetime.fromisoformat(v.replace('/','-')).replace(tzinfo=dt.timezone.utc).timestamp()
            t-=18 if scale=='GPST' else 0
        else:
            assert scale=='GPST','week/seconds time format must be GPST'
            w,s=int(f[0]),float(f[1]);assert 1000<w<4000 and 0<=s<604800
            t=GPS0+w*604800+s-18
        lat,lon,h=map(float,f[2:5]);q,sv=map(int,f[5:7]);n,e,u,ne,eu,un=map(float,f[7:13])
        sq=lambda x:math.copysign(x*x,x)
        C=np.array([[e*e,sq(ne),sq(eu)],[sq(ne),n*n,sq(un)],[sq(eu),sq(un),u*u]])
        assert -90<=lat<=90 and -180<=lon<=180
        valid=bool(np.isfinite(C).all() and np.linalg.eigvalsh(C).min()>0 and all(map(math.isfinite,(lat,lon,h))))
        out.append(dict(t=t,lat=lat,lon=lon,h=h,q=q,sv=sv,cov=C.tolist(),cov_valid=valid,sdn=n,sde=e,sdu=u,age=float(f[13]),ratio=float(f[14])))
    assert out and all(a['t']<b['t'] for a,b in zip(out,out[1:])), 'RTK timestamps invalid'
    return out,scale
