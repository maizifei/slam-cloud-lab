"""Scheduler causality, conservative recovery, motion and watchdog self-tests."""
import numpy as np
from scheduler import Scheduler,COV,config
G={'origin_lat_lon_ellipsoid_h':[0.,0.,0.],'T_enu_map':np.eye(4).tolist(),'antenna_in_imu_m':[0.,0.,0.],
   'query_truth_read':False,'query_fit':False}
S=1_000_000_000
def fix(lon=0.):
    return dict(frame='gnss_antenna',status=0,service=0,lat_lon_h=[0.,lon,0.],cov_type=2,covariance=COV)
def fill(q,last,delta=None):
    for i in range(last+1):
        t=i*100_000_000;q.lio(t,np.eye(4))
        q.gnss(t,fix(delta if delta is not None and i==last else 0.))
def run():
    a=Scheduler('age-full',G,np.eye(4))
    assert a.decide(0)['reason']=='no_fix'
    fill(a,30)
    b=a.decide(1*S);assert b['reason']=='recovery_hold' and b['latest_fix_ns']==1*S
    b=a.decide(2*S);assert not b['attempt'] and b['latest_fix_ns']==2*S # future callback stamps excluded
    b=a.decide(4*S);assert b['attempt'] and b['reason']=='stale_fix'
    a=Scheduler('motion-full',G,np.eye(4));fill(a,30)
    b=a.decide(3*S);assert not b['attempt'] and b['motion']['consistent']
    a=Scheduler('motion-full',G,np.eye(4));fill(a,30,.00002)
    b=a.decide(3*S);assert b['attempt'] and b['reason']=='motion_inconsistent'
    a=Scheduler('watchdog-full',G,np.eye(4));fill(a,130)
    b=a.decide(3*S);assert b['attempt'] and b['reason']=='healthy_watchdog'
    assert a.decide(4*S)['reason']=='healthy_skip'
    assert a.decide(13*S)['reason']=='healthy_watchdog'
    a=Scheduler('motion-full',G,np.eye(4))
    fill(a,10);a.lio(3*S,np.eye(4));a.gnss(3*S,fix())
    assert a.decide(3*S)['reason']=='recovery_hold' # reset after gap
    a=Scheduler('motion-full',G,np.eye(4))
    for i in range(31):a.gnss(i*100_000_000,fix())
    assert a.decide(3*S)['reason']=='motion_lio_bracket_unavailable'
    # Retention case is a map-load selector only; it must not affect policy.
    cases=['watchdog-full','watchdog-balanced-52','watchdog-balanced-26','watchdog-historical-light']
    reference=None
    for case in cases:
        q=Scheduler(case,G,np.eye(4));fill(q,150)
        r=[q.decide(t*S) for t in range(3,15)]
        if reference is None:reference=r
        else:assert r==reference
    print('causal scheduler (future stamps, gap/recovery, motion, watchdog and retention equivalence) PASS')
if __name__=='__main__':run()

