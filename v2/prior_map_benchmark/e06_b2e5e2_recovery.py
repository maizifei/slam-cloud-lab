"""Bounded, causal GLIM LOST recovery candidate. Never reads reference data.
The prior native TRACKING label is not a certificate of correctness.
"""
import bisect,math
import numpy as np
from scipy.spatial.transform import Rotation
PROFILES=('HOLD','LIO_DELTA')
MAX_AGE_NS=5_000_000_000
MAX_TRANSLATION_M=10.
MAX_ANGLE_DEG=45.
def nearest(ts,t):
    i=bisect.bisect_left(ts,t);cand=ts[max(0,i-1):i+1]
    return min(cand,key=lambda x:abs(x-t)) if cand else None
def compose(anchor,old,new,profile):
    assert profile in PROFILES
    a,b,c=map(lambda v:np.asarray(v,dtype=float),(anchor,old,new))
    assert all(len(x)==7 and np.isfinite(x).all() and abs(np.linalg.norm(x[3:])-1)<.01 for x in (a,b,c))
    A,B,C=[Rotation.from_quat(x[3:]) for x in (a,b,c)]
    dp=B.inv().apply(c[:3]-b[:3]);dq=B.inv()*C;length=float(np.linalg.norm(dp));angle=float(np.degrees(dq.magnitude()))
    if length>MAX_TRANSLATION_M or angle>MAX_ANGLE_DEG:return None,length,angle
    return (a.tolist() if profile=='HOLD' else [*(a[:3]+A.apply(dp)).tolist(),*(A*dq).as_quat().tolist()]),length,angle
def candidate(profile,stamp,target,plan,poses,statuses,sends):
    if stamp not in plan:return None
    # Only callbacks observed by current original scheduled release, not late callbacks
    # which might have arrived while the driver lagged behind schedule.
    ss=[x for x in statuses if x[1]<=target]
    if not ss or ss[-1][2]!=3:return None
    lost=ss[-1];prior=[x for x in ss if x[2]==1 and x[1]<lost[1] and x[3]==lost[3] and 0<stamp-x[0]<=MAX_AGE_NS and x[6]==0]
    if not prior:return None
    bypose={p[0]:p for p in poses if p[1]<=min(target,lost[1]) and p[2]=='map'}
    prev={x[0]:x for x in sends if x[3]<=target};ts=sorted(prev)
    for st in reversed(prior):
        pa=bypose.get(st[0]);q=nearest(ts,st[0])
        if pa is None or q is None or abs(q-st[0])>1_000_000 or q not in plan or pa[1]<prev[q][3]:continue
        if not (0<stamp-q<=MAX_AGE_NS):continue
        predicted,delta_m,delta_deg=compose(pa[3:],plan[q]['pose'],plan[stamp]['pose'],profile)
        if predicted is None:return None
        return dict(profile=profile,query_ns=stamp,query_release_ns=target,anchor_query_ns=q,anchor_native_stamp_ns=pa[0],
            anchor_pose=pa[3:],anchor_receive_ns=pa[1],anchor_status_receive_ns=st[1],lost_receive_ns=lost[1],lost_reset_count=lost[3],
            anchor_lio=plan[q],query_lio=plan[stamp],delta_m=delta_m,delta_deg=delta_deg,seed_pose=predicted)
    return None
