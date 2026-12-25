"""Estimator-boundary GNSS policy; no reference or RTK assumptions."""
import numpy as np
def observation(msg,horizontal_limit=None):
    c=np.asarray(msg.position_covariance,dtype=float).reshape(3,3)
    lla=np.array([msg.latitude,msg.longitude,msg.altitude],dtype=float)
    if msg.status.status<0 or msg.position_covariance_type<=0 or not np.isfinite(lla).all() or abs(lla[0])>90 or abs(lla[1])>180:return None
    if not np.isfinite(c).all() or not np.allclose(c,c.T) or np.min(np.linalg.eigvalsh(c))<=0:return None
    if horizontal_limit is not None and max(np.sqrt(c[0,0]),np.sqrt(c[1,1]))>horizontal_limit:return None
    return dict(stamp_ns=int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec),lla_deg_m=lla.tolist(),covariance_enu_m2=c.tolist(),heading=None,rtk=False)
