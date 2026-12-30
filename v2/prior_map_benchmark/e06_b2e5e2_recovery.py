"""Bounded, causal GLIM LOST recovery candidate. Never reads reference data.
The prior native TRACKING label is not a certificate of correctness.
"""
import bisect,math
PROFILES=('HOLD','LIO_DELTA')
MAX_AGE_NS=5_000_000_000
MAX_TRANSLATION_M=10.
MAX_ANGLE_DEG=45.
def nearest(ts,t):
    i=bisect.bisect_left(ts,t);cand=ts[max(0,i-1):i+1]
    return min(cand,key=lambda x:abs(x-t)) if cand else None
def qnorm(q):
    n=math.sqrt(sum(x*x for x in q));assert n>0 and math.isfinite(n)
    return [v/n for v in q]
def qconj(q):return [-q[0],-q[1],-q[2],q[3]]
def qmul(a,b):
    x,y,z,w=a;X,Y,Z,W=b
    return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]
def qrotate(q,v):return qmul(qmul(q,[*v,0.]),qconj(q))[:3]
def compose(anchor,old,new,profile):
    assert profile in PROFILES
    a,b,c=[list(map(float,v)) for v in (anchor,old,new)]
    assert all(len(x)==7 and all(math.isfinite(v) for v in x) and abs(math.sqrt(sum(v*v for v in x[3:]))-1)<.01 for x in (a,b,c))
    A,B,C=[qnorm(x[3:]) for x in (a,b,c)]
    dp=qrotate(qconj(B),[c[i]-b[i] for i in range(3)]);dq=qnorm(qmul(qconj(B),C))
    length=math.sqrt(sum(v*v for v in dp));angle=math.degrees(2*math.atan2(math.sqrt(sum(v*v for v in dq[:3])),abs(dq[3])))
    if length>MAX_TRANSLATION_M or angle>MAX_ANGLE_DEG:return None,length,angle
    delta=qrotate(A,dp)
    return (a if profile=='HOLD' else [*[a[i]+delta[i] for i in range(3)],*qnorm(qmul(A,dq))]),length,angle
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
