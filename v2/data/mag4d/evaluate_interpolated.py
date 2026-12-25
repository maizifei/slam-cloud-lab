import sys,json,csv
from pathlib import Path
import numpy as np
a=np.load('/tmp/mag4d-estimate.npy')
with open(sys.argv[1]) as f:
    b=np.array([[float(r[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(f)])
assert np.isfinite(b).all() and (np.diff(b[:,0])>0).all()
idx=np.searchsorted(b[:,0],a[:,0]).clip(1,len(b)-1)
idx-=abs(b[idx-1,0]-a[:,0])<abs(b[idx,0]-a[:,0])
delta=b[idx,0]-a[:,0]
norm=np.linalg.norm(a[:,4:8],axis=1)
diagnostic=dict(estimate_count=len(a),reference_count=len(b),association_signed_ms=np.percentile(delta*1000,[0,1,50,99,100]).tolist(),association_rates={str(ms):float(np.mean(abs(delta)<=ms/1000)) for ms in (10,30,50,100,200)},quaternion_norm=np.percentile(norm,[0,1,50,99,100]).tolist(),quaternion_invalid_count=int(np.sum(abs(norm-1)>=.001)),zero_quaternion_count=int(np.sum(norm<1e-8)),estimate_interval_s=np.percentile(np.diff(a[:,0]),[0,50,99,100]).tolist(),reference_interval_s=np.percentile(np.diff(b[:,0]),[0,50,99,100]).tolist(),start_difference_s=float(a[0,0]-b[0,0]),end_difference_s=float(a[-1,0]-b[-1,0]),promotion=False)
Path('evidence07/diagnostic.json').write_text(json.dumps(diagnostic,indent=2));print(json.dumps(diagnostic),flush=True)
# Interpolate reference position only: no attitude metric is claimed.
t=a[:,0];j=np.searchsorted(b[:,0],t).clip(1,len(b)-1)
gap=b[j,0]-b[j-1,0]
ok=(t>=b[0,0])&(t<=b[-1,0])&(gap<=.15)
coverage=float(ok.mean())
assert coverage>=.90
a=a[ok];j=j[ok];t=t[ok]
alpha=(t-b[j-1,0])/(b[j,0]-b[j-1,0])
xyz=b[j-1,1:4]+alpha[:,None]*(b[j,1:4]-b[j-1,1:4])
b=np.column_stack([t,xyz])
q=a[:,4:8];norm=np.linalg.norm(q,axis=1)
assert np.isfinite(norm).all() and np.min(norm)>.99 and np.max(norm)<1.01
raw_quaternion_gate=bool(np.max(abs(norm-1))<.001)
q=q/norm[:,None]
v=np.array([-.011,-.02329,.04412])
u=q[:,:3];w=q[:,3,None]
lidar=a[:,1:4]+v+2*np.cross(u,np.cross(u,v)+w*v)
def metrics(x):
    y=b[:,1:4];xc=x-x.mean(0);yc=y-y.mean(0)
    U,_,V=np.linalg.svd(xc.T@yc);D=np.eye(3);D[-1,-1]=np.linalg.det(U@V)
    R=U@D@V;z=xc@R+y.mean(0);e=z-y;d=np.linalg.norm(e,axis=1)
    horizons={}
    for dt in (1,10,30,60):
        t=a[:,0];mask=t+dt<=t[-1];tt=t[mask]+dt
        if not mask.any():continue
        j=np.searchsorted(t,tt).clip(1,len(t)-1)
        valid=(t[j]-t[j-1])<=.3
        if not valid.any():continue
        dz=np.column_stack([np.interp(tt,t,z[:,i]) for i in range(3)])-z[mask]
        dy=np.column_stack([np.interp(tt,t,y[:,i]) for i in range(3)])-y[mask]
        horizons[str(dt)]=dict(pairs=int(valid.sum()),aligned_displacement_rmse_m=float(np.sqrt(np.mean(np.sum((dz-dy)[valid]**2,axis=1)))))
    return dict(ate_rmse_m=float(np.sqrt(np.mean(d*d))),mean_m=float(d.mean()),median_m=float(np.median(d)),max_m=float(d.max()),horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical_rmse_m=float(np.sqrt(np.mean(e[:,2]**2))),relative_displacement=horizons)
r=dict(matches=len(a),reference_coverage=len(a)/int(sys.argv[2]),max_association_error_s=float(np.max(abs(a[:,0]-b[:,0]))),imu_pose_hypothesis=metrics(a[:,1:4]),lidar_pose_hypothesis=metrics(lidar),reference_pose_frame_verified=False,alignment='fixed scale SE3; reference position interpolation, max bracket 150ms, no extrapolation',interpolation_coverage=coverage,raw_quaternion_gate=raw_quaternion_gate,diagnostic_only=True,promotion=False)
Path('evidence07/accuracy.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))
assert raw_quaternion_gate,'raw quaternion quality gate failed; diagnostic metrics retained'
