"""Descriptive alignment attitude state (NOT attitude truth/error).
Report estimated inclination and heading changes over the same windows.
"""
import json,sys,pathlib
import numpy as np
IDS=('C00','C10','C01','C11')
def angles(path):
    a=np.genfromtxt(path,delimiter=',',names=True)
    q=np.column_stack([a[k] for k in ('qx','qy','qz','qw')])
    ok=np.isfinite(q).all(axis=1)&np.isfinite(a['timestamp'])&(np.linalg.norm(q,axis=1)>0)
    q=q[ok];t=a['timestamp'][ok];norm=np.linalg.norm(q,axis=1)
    assert len(t)>10 and np.all(np.diff(t)>0) and np.max(abs(norm-1))<.01,path
    x,y,z,w=(q/norm[:,None]).T
    # R*ez vs ez, derived from aligned reference quaternion; sign does not imply accuracy.
    tilt=np.degrees(np.arctan2(np.hypot(2*(x*z+w*y),2*(y*z-w*x)),1-2*(x*x+y*y)))
    heading=np.degrees(np.unwrap(np.arctan2(2*(x*y+w*z),1-2*(y*y+z*z))))
    return t,tilt,heading
def summary(t,tilt,heading,a,b):
    m=(t>=a)&(t<=b)
    if not m.any():return dict(n=0)
    p=tilt[m];h=heading[m]
    return dict(n=int(m.sum()),first_utc=float(t[m][0]),last_utc=float(t[m][-1]),
      estimated_tilt_start_deg=float(p[0]),estimated_tilt_end_deg=float(p[-1]),estimated_tilt_max_deg=float(p.max()),
      estimated_heading_delta_deg=float(h[-1]-h[0]),estimated_heading_range_deg=float(np.ptp(h)))
def main(root,out,kind,reference):
    if kind=='msn':
        d=json.loads(pathlib.Path(reference).read_text())
        windows=[(g['last_fixed_utc'],g['next_fixed_utc']) for g in d['gaps']]
    elif kind=='rtk':
        t0=float(np.loadtxt(reference,ndmin=2)[0,0])
        d=json.loads((root/'C00/run10_metrics.json').read_text())
        windows=[(t0+g['start_s'],t0+g['end_s']) for g in d['gaps_min_5s']]
    else:raise ValueError(kind)
    rr={v:angles(root/v/'reference_alignment.csv') for v in IDS}
    start=max(float((root/v/'heading_alignment.txt').read_text().split()[0]) for v in IDS)
    lo=max(start,max(x[0][0] for x in rr.values()));hi=min(x[0][-1] for x in rr.values())
    assert hi>lo
    result={'limitation':'Estimated reference-alignment attitude only; not true inclination/error or a certified gravity reference.',
            'common_post_lock_window':[lo,hi],
            'variants':{v:summary(*x,lo,hi) for v,x in rr.items()},'gaps':[]}
    for a,b in windows:
        a=max(a,lo);b=min(b,hi)
        if b<=a:continue
        result['gaps'].append({'start_utc':a,'end_utc':b,'duration_s':b-a,'variants':{v:summary(*x,a,b) for v,x in rr.items()}})
    out.write_text(json.dumps(result,indent=2,allow_nan=False));print('reference attitude statistics saved',out)
if __name__=='__main__':
    main(pathlib.Path(sys.argv[1]),pathlib.Path(sys.argv[2]),sys.argv[3],sys.argv[4])
