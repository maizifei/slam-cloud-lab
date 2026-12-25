"""WGS84 ellipsoidal LLA to local ENU, independent of reference trajectory."""
import numpy as np
def ecef(lla):
    lat,lon=np.deg2rad(lla[:2]);h=lla[2]
    a=6378137.;e2=6.6943799901413165e-3
    n=a/np.sqrt(1-e2*np.sin(lat)**2)
    return np.array([(n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)])
def rotation(lla):
    p,l=np.deg2rad(lla[:2]);s,c=np.sin(p),np.cos(p);u,v=np.sin(l),np.cos(l)
    return np.array([[-u,v,0],[-s*v,-s*u,c],[c*v,c*u,s]])
def project(obs,origin):
    lla=obs['lla_deg_m'];r=rotation(origin);q=r@rotation(lla).T
    cov=q@np.asarray(obs['covariance_enu_m2'])@q.T
    return r@(ecef(lla)-ecef(origin)),cov
