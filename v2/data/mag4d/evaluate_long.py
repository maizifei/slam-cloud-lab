import sys,json,csv
from pathlib import Path
import numpy as np
a=np.load('/tmp/mag4d-estimate.npy')
with open(sys.argv[1]) as f:
    b=np.array([[float(r[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(f)])
assert np.isfinite(b).all() and (np.diff(b[:,0])>0).all()
idx=np.searchsorted(b[:,0],a[:,0]).clip(1,len(b)-1)
idx-=abs(b[idx-1,0]-a[:,0])<abs(b[idx,0]-a[:,0])
ok=abs(b[idx,0]-a[:,0])<=.03
a=a[ok];b=b[idx[ok]]
assert len(a)>=.90*len(np.load('/tmp/mag4d-estimate.npy'))
q=a[:,4:8];assert np.max(abs(np.linalg.norm(q,axis=1)-1))<.001
q=q/np.linalg.norm(q,axis=1)[:,None]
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
r=dict(matches=len(a),reference_coverage=len(a)/int(sys.argv[2]),max_association_error_s=float(np.max(abs(a[:,0]-b[:,0]))),imu_pose_hypothesis=metrics(a[:,1:4]),lidar_pose_hypothesis=metrics(lidar),reference_pose_frame_verified=False,alignment='fixed scale SE3; nearest reference <=30ms',promotion=False)
Path('evidence07/accuracy.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))
