from e06_b2c_causal import make_plan
import numpy as np
def r(t,recv,p):
    return dict(stamp_ns=t,recv_mono_ns=recv,frame='world',pose=[p,0,0,0,0,0,1])
def main():
    # Native source at 102 is already delivered but lies in the future for scan 100.
    # Native source at 99 is not yet delivered. Neither is admissible.
    ss=[r(90,1000,1),r(99,1030,2),r(102,1001,3)]
    ext=np.r_[[.1,0,0],np.eye(3).ravel()]
    p,m=make_plan(ss,[(100,100),(105,135)],dict(schedule_mono_ns=1005,first_bag_ns=100),ext,age_limit_ns=20)
    assert not m and p[100]['source_stamp_ns']==90 and p[105]['source_stamp_ns']==102
    assert abs(p[100]['pose'][0]-1.1)<1e-12
    p,m=make_plan(ss,[(150,170)],dict(schedule_mono_ns=1005,first_bag_ns=100),ext,age_limit_ns=20)
    assert not p and len(m)==1
    print('causal time and extrinsic checks passed')
if __name__=='__main__':main()
