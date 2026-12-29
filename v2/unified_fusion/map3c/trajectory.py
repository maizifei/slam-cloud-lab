"""Exact-nanosecond bounded, fixed-gauge trajectory comparison.
No nearest-neighbor position comparison, time offset fit, extrapolation, or GT.
"""
import csv
from decimal import Decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
MAX_BRACKET_NS=70_000_000
def tape(path):
    rows=[x.split() for x in Path(path).read_text().splitlines() if x.strip() and not x.startswith('#')]
    assert all(len(x)==8 for x in rows)
    ns=np.array([int(Decimal(x[0])*1_000_000_000) for x in rows],np.int64)
    v=np.array([x[1:] for x in rows],float)
    assert len(ns)>1 and np.all(np.diff(ns)>0) and np.isfinite(v).all()
    assert np.max(abs(np.linalg.norm(v[:,3:],axis=1)-1))<1e-5
    return ns,v
def anchor(path):
    with Path(path).open() as f:r=list(csv.DictReader(f))
    assert [x['event'] for x in r]==['capture','received','bound']
    def pose(x):
        t=np.eye(4);t[:3,:3]=Rotation.from_quat([float(x[k]) for k in ('qx','qy','qz','qw')]).as_matrix();t[:3,3]=[float(x[k]) for k in ('tx','ty','tz')];return t
    a,b,w=map(pose,r);assert np.max(abs(w@a-b))<1e-8
    return w
def metric(v):
    v=np.asarray(v,float)
    return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.quantile(v,.95)),max=float(v.max())) if len(v) else None
def map_pose(pos,rot,W,lever):
    W=np.asarray(W,float);lever=np.asarray(lever,float)
    assert W.shape==(4,4) and np.isfinite(W).all() and np.max(abs(W[:3,:3].T@W[:3,:3]-np.eye(3)))<1e-6 and abs(np.linalg.det(W[:3,:3])-1)<1e-6 and np.array_equal(W[3],[0,0,0,1])
    return (pos+rot.apply(lever))@W[:3,:3].T+W[:3,3],Rotation.from_matrix(W[:3,:3])*rot
def compare(base,candidate,W0,W1,lever,windows):
    t0,v0=base;t1,v1=candidate
    # Native output is 20 Hz; preserve 70 ms maximum bracket, not an arbitrary tolerance.
    assert len(t0)>11000 and len(t1)>11000 and np.max(np.diff(t0))<=MAX_BRACKET_NS and np.max(np.diff(t1))<=MAX_BRACKET_NS
    assert abs(t0[0]-t1[0])<=MAX_BRACKET_NS and abs(t0[-1]-t1[-1])<=MAX_BRACKET_NS
    # Evaluate on exact reference timestamps contained in the candidate interval.
    inside=(t0>=t1[0])&(t0<=t1[-1]);ts=t0[inside];x0=v0[inside]
    assert len(ts)>=.999*len(t0)
    hi=np.searchsorted(t1,ts);assert np.all(hi<len(t1))
    exact=t1[hi]==ts;lo=np.where(exact,hi,hi-1)
    assert np.all(lo>=0) and np.all(t1[lo]<=ts) and np.all(ts<=t1[hi])
    span=t1[hi]-t1[lo];assert np.all(span<=MAX_BRACKET_NS)
    u=np.divide(ts-t1[lo],span,out=np.zeros(len(ts),float),where=span>0)
    pos=v1[lo,:3]*(1-u[:,None])+v1[hi,:3]*u[:,None]
    rb=Rotation.from_quat(x0[:,3:])
    rc=Slerp((t1-t1[0])/1e9,Rotation.from_quat(v1[:,3:]))((ts-t1[0])/1e9)
    b,r0=map_pose(x0[:,:3],rb,W0,lever);c,r1=map_pose(pos,rc,W1,lever)
    z=np.linalg.norm(b-c,axis=1);dr=np.degrees((r0.inv()*r1).magnitude())
    # Exact-only metrics remain independently visible.
    zexact=z[exact];rexact=dr[exact]
    steps=np.linalg.norm(np.diff(v1[:,:3],axis=0),axis=1);times=t1[1:]
    detail=[]
    for label,beg,end in windows:
        assert beg<end
        m=(ts>=beg)&(ts<end);a=(ts>=end)&(ts<end+5_000_000_000)
        detail.append(dict(label=label,window_ns=[beg,end],during_position_difference_m=metric(z[m]),during_rotation_difference_deg=metric(dr[m]),
          first_5s_after_position_difference_m=metric(z[a]),first_5s_after_rotation_difference_deg=metric(dr[a]),
          during_raw_step_m=metric(steps[(times>=beg)&(times<end)]),first_5s_after_raw_step_m=metric(steps[(times>=end)&(times<end+5_000_000_000)])))
    return dict(base_native_count=len(t0),candidate_native_count=len(t1),compared_count=len(ts),exact_count=int(exact.sum()),
      interpolated_count=int((~exact).sum()),exact_fraction_of_shorter=float(exact.sum()/min(len(t0),len(t1))),
      bounded_comparison_coverage=float(len(ts)/len(t0)),uncompared_base_outside_candidate=int((~inside).sum()),
      interpolation_bracket_ns_max=int(span.max()),max_native_step_ns=[int(np.diff(t0).max()),int(np.diff(t1).max())],
      exact_only_position_difference_m=metric(zexact),exact_only_rotation_difference_deg=metric(rexact),
      whole_fixed_map_position_difference_m=metric(z),whole_fixed_map_rotation_difference_deg=metric(dr),
      raw_candidate_step_m=metric(steps),windows=detail,linear_position_slerp_rotation=True,position_lever_after_interpolation=True,
      extrapolated=0,query_pose_fit=False,continuous_difference_not_error=True,continuous_truth=False)
