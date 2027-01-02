"""Bounded retrospective scan compensation, with explicit state dependency.
No extrapolation and no claim of physical receipt time or real-time runtime."""
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
def pose(v):
    O=np.eye(4);O[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();O[:3,3]=v[:3];return O
def indexed(headers,t,lo_ns,hi_ns):
    # The entire output roster must match a contiguous tail of actual input
    # scans within the declared state-minus-header envelope; no per-scan fit.
    h=np.asarray(headers,np.int64);t=np.asarray(t,np.int64)
    assert len(h)>=len(t)>20 and np.all(np.diff(h)>0) and np.all(np.diff(t)>0)
    h=h[-len(t):];d=t-h;assert np.all((d>=lo_ns)&(d<=hi_ns)),(int(d.min()),int(d.max()))
    return {int(x):i for i,x in enumerate(h)}
def compensate(xyz,pt,k,t,v,E):
    if k is None:return None,None,dict(reason='startup_state_unavailable')
    ns=int(t[k]);a=min(int(pt.min()),ns);b=max(int(pt.max()),ns)
    i=int(np.searchsorted(t,a,side='right')-1);j=int(np.searchsorted(t,b,side='left'))
    if i<0 or j>=len(t) or i>=j:return None,None,dict(reason='unbracketed')
    aa=t[i:j+1];bb=v[i:j+1];maxgap=int(np.diff(aa).max())
    if maxgap>180_000_000 or int(t[j])-ns>300_000_000:return None,None,dict(reason='motion_gap_or_delay')
    tt=(aa-aa[0])/1e9;xx=(pt-aa[0])/1e9
    assert xx.min()>=tt[0] and xx.max()<=tt[-1]
    R=Slerp(tt,Rotation.from_quat(bb[:,3:]))(xx);P=np.column_stack([np.interp(xx,tt,bb[:,i]) for i in range(3)])
    z=xyz@E[:3,:3].T+E[:3,3];O=pose(v[k]);cloud=(R.apply(z)+P-O[:3,3])@O[:3,:3]
    return cloud,O,dict(reason='associated',state_ns=ns,point_min_ns=int(pt.min()),point_max_ns=int(pt.max()),motion_bracket_ns=[int(t[i]),int(t[j])],available_after_lio_state_ns=int(t[j]),additional_dependency_delay_ns=int(t[j])-ns,max_bracket_gap_ns=maxgap,extrapolated_points=0)
