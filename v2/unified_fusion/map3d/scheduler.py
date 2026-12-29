"""Causal map match scheduler on observed FIX-only GNSS and LIO callbacks.
Never edits or rejects GNSS factors, reads no future tape or HF state.
"""
from bisect import bisect_left,bisect_right
import math
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
CASES={
 'age-full':dict(motion=False,watchdog_s=None,map_case='tiles-100'),
 'motion-full':dict(motion=True,watchdog_s=None,map_case='tiles-100'),
 'watchdog-full':dict(motion=True,watchdog_s=10.,map_case='tiles-100'),
 'watchdog-75':dict(motion=True,watchdog_s=10.,map_case='tiles-75'),
 'watchdog-balanced-52':dict(motion=True,watchdog_s=10.,map_case='balanced-52'),
 'watchdog-balanced-26':dict(motion=True,watchdog_s=10.,map_case='balanced-26'),
 'watchdog-historical-light':dict(motion=True,watchdog_s=10.,map_case='historical-light'),
 'watchdog-normal-priority-26':dict(motion=True,watchdog_s=10.,map_case='normal-priority-26'),
}
FRESH_NS=300_000_000
STABLE_NS=2_000_000_000
MOTION_NS=2_000_000_000
MOTION_TOL_NS=200_000_000
MAX_LIO_BRACKET_NS=200_000_000
COV=[.04,0.,0.,0.,.04,0.,0.,0.,.09]
def config(case):
    assert case in CASES
    return dict(stage='Map-3-D1-causal-scheduler',case=case,**CASES[case],
      freshness_ns=FRESH_NS,continuous_recovery_ns=STABLE_NS,motion_window_ns=MOTION_NS,
      motion_window_tolerance_ns=MOTION_TOL_NS,max_lio_bracket_ns=MAX_LIO_BRACKET_NS,
      horizontal_residual_floor_m=.5,horizontal_residual_motion_scale=.10,
      past_callback_only=True,fix_only_source_contract=True,gnss_factor_filtering=False,
      hf_feedback=False,query_truth_read=False,future_gap_knowledge=False,promotion=False)
def ecef_rot(lla):
    lat,lon=np.deg2rad(lla[:2]);h=lla[2];s,c=np.sin(lat),np.cos(lat);u,v=np.sin(lon),np.cos(lon)
    n=6378137./np.sqrt(1.-6.6943799901413165e-3*s*s)
    return np.array([(n+h)*c*v,(n+h)*c*u,(n*(1.-6.6943799901413165e-3)+h)*s]),np.array([[-u,v,0],[-s*v,-s*u,c],[c*v,c*u,s]])
def fix_data(msg):
    return dict(frame=msg.header.frame_id,status=int(msg.status.status),service=int(msg.status.service),
        lat_lon_h=[float(msg.latitude),float(msg.longitude),float(msg.altitude)],cov_type=int(msg.position_covariance_type),
        covariance=list(msg.position_covariance))
def is_valid(x):
    # Only this dataset's already admitted FIX-only tape is used. NavSatFix
    # status=0 by itself is not a general RTK fixed-solution indicator.
    return (x['frame']=='gnss_antenna' and x['status']==0 and x['cov_type']==2 and
        x['covariance']==COV and np.isfinite(x['lat_lon_h']).all() and
        abs(x['lat_lon_h'][0])<=90 and abs(x['lat_lon_h'][1])<=180)
class Scheduler:
    def __init__(self,case,geo,A):
        self.cfg=config(case);self.gn=[];self.gt=[];self.lt=[];self.lp=[];self.last_attempt=None;self.last_decision=None
        self.origin,self.R=ecef_rot(geo['origin_lat_lon_ellipsoid_h']);self.E=np.array(geo['T_enu_map'])@np.array(A)
        self.lever=np.array(geo['antenna_in_imu_m'],float)
        assert self.E.shape==(4,4) and self.lever.shape==(3,) and not geo['query_truth_read'] and not geo['query_fit']
    def lio(self,t,T):
        assert not self.lt or t>self.lt[-1]
        T=np.array(T,float);assert T.shape==(4,4) and np.isfinite(T).all()
        self.lt.append(t);self.lp.append(T)
    def gnss(self,t,x):
        assert not self.gt or t>self.gt[-1]
        valid=bool(is_valid(x));start=t if valid else None
        if self.gn and valid and self.gn[-1]['valid'] and t-self.gt[-1]<=FRESH_NS:
            start=self.gn[-1]['start']
        self.gt.append(t)
        self.gn.append(dict(valid=valid,start=start,enu=(self.R@(ecef_rot(x['lat_lon_h'])[0]-self.origin)).tolist() if valid else None))
    def antenna(self,q,t):
        # Both LIO brackets must have already arrived and not lie after the
        # source epoch of the scan under consideration.
        h=bisect_left(self.lt,q)
        if h==len(self.lt) or self.lt[h]>t:return None
        if self.lt[h]==q:l=h;T=self.lp[h]
        else:
            l=h-1
            if l<0 or self.lt[h]-self.lt[l]>MAX_LIO_BRACKET_NS:return None
            u=(q-self.lt[l])/(self.lt[h]-self.lt[l])
            a,b=self.lp[l],self.lp[h];T=np.eye(4)
            T[:3,3]=(1-u)*a[:3,3]+u*b[:3,3]
            T[:3,:3]=Slerp([0.,1.],Rotation.from_matrix([a[:3,:3],b[:3,:3]]))([u]).as_matrix()[0]
        v=self.E[:3,:3]@(T[:3,3]+T[:3,:3]@self.lever)+self.E[:3,3]
        return v,[self.lt[l],self.lt[h]]
    def decide(self,t):
        assert self.last_decision is None or t>self.last_decision
        self.last_decision=t;k=bisect_right(self.gt,t)-1
        d=dict(source_ns=t,gnss_callbacks=len(self.gt),lio_callbacks=len(self.lt),
            latest_fix_ns=None,fix_age_ns=None,continuous_fixed_ns=None,motion=None,
            last_attempt_ns=self.last_attempt,attempt=True,reason='no_fix')
        if k>=0:
            g=self.gn[k];v=self.gt[k];age=t-v;d.update(latest_fix_ns=v,fix_age_ns=age)
            if not g['valid']:d['reason']='invalid_fix'
            elif age>FRESH_NS:d['reason']='stale_fix'
            else:
                dur=v-g['start'];d['continuous_fixed_ns']=dur
                if dur<STABLE_NS:d['reason']='recovery_hold'
                else:
                    d['reason']='healthy_fixed';healthy=True
                    if self.cfg['motion']:
                        target=v-MOTION_NS
                        j=bisect_right(self.gt,target)-1
                        # Only compare an earlier member of the uninterrupted
                        # fix run, with a bounded 2-s chord and LIO support.
                        if j<0 or self.gt[j]<g['start'] or v-self.gt[j]>MOTION_NS+MOTION_TOL_NS or not self.gn[j]['valid']:
                            healthy=False;d['reason']='motion_history_unavailable'
                        else:
                            a,b=self.antenna(self.gt[j],t),self.antenna(v,t)
                            if a is None or b is None:healthy=False;d['reason']='motion_lio_bracket_unavailable'
                            else:
                                dg=np.array(g['enu'])-self.gn[j]['enu'];dl=b[0]-a[0]
                                res=dg-dl;err=float(np.linalg.norm(res[:2]));limit=.5+.10*max(float(np.linalg.norm(dg[:2])),float(np.linalg.norm(dl[:2])))
                                d['motion']=dict(gnss_epochs_ns=[self.gt[j],v],lio_brackets_ns=[a[1],b[1]],
                                    horizontal_residual_m=err,limit_m=limit,vertical_residual_m=float(res[2]),
                                    gnss_delta_enu_m=dg.tolist(),lio_delta_enu_m=dl.tolist(),consistent=err<=limit)
                                healthy=err<=limit
                                if not healthy:d['reason']='motion_inconsistent'
                    if healthy:
                        watch=self.cfg['watchdog_s']
                        if watch is not None and (self.last_attempt is None or t-self.last_attempt>=int(watch*1e9)):
                            d['reason']='healthy_watchdog'
                        else:d.update(attempt=False,reason='healthy_skip')
        if d['attempt']:self.last_attempt=t
        return d


