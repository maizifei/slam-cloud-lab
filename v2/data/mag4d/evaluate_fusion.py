"""Matched reference-clock position evaluation; diagnostic frame hypotheses."""
import sys,json,csv
from pathlib import Path
import numpy as np
out=Path('/tmp/mag4d-fusion')
with open(sys.argv[1]) as f:
    ref=np.array([[float(r[k]) for k in ('timestamp','x','y','z')] for r in csv.DictReader(f)])
assert np.isfinite(ref).all() and np.all(np.diff(ref[:,0])>0)
tracks={'lio':np.load('/tmp/mag4d-estimate.npy'),'local':np.loadtxt(out/'hf_local.tum',ndmin=2)}
if sys.argv[2]=='campus':tracks['global']=np.loadtxt(out/'traj_online.txt',ndmin=2)
def interpolate(a,t):
    assert a.shape[1]>=8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    j=np.searchsorted(a[:,0],t).clip(1,len(a)-1)
    ok=(t>=a[0,0])&(t<=a[-1,0])&(a[j,0]-a[j-1,0]<=.2)
    p=np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in range(1,4)])
    return p,ok
def metric(x,y,t):
    def align(a,b):
        u,_,v=np.linalg.svd((a-a.mean(0)).T@(b-b.mean(0)));d=np.eye(3);d[-1,-1]=np.linalg.det(u@v);r=u@d@v
        return r,b.mean(0)-a.mean(0)@r
    def err(z):
        e=z-y;return dict(rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),horizontal=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),vertical=float(np.sqrt(np.mean(e[:,2]**2))),max=float(np.max(np.linalg.norm(e,axis=1))))
    r,b=align(x,y);z=x@r+b
    first=t<=t[0]+30
    r0,b0=align(x[first],y[first])
    horizons={}
    for dt in (1,10,30,60):
        m=t+dt<=t[-1];tt=t[m]+dt;j=np.searchsorted(t,tt).clip(1,len(t)-1);valid=t[j]-t[j-1]<=.2
        if valid.any():
            dz=np.column_stack([np.interp(tt,t,z[:,i]) for i in range(3)])-z[m]
            dy=np.column_stack([np.interp(tt,t,y[:,i]) for i in range(3)])-y[m]
            horizons[str(dt)]=float(np.sqrt(np.mean(np.sum((dz-dy)[valid]**2,axis=1))))
    return dict(se3=err(z),first_30s_alignment=err(x@r0+b0),relative_displacement_rmse=horizons,max_step_m=float(np.max(np.linalg.norm(np.diff(x,axis=0),axis=1))))
def evaluate(names):
    t=ref[:,0];mask=np.ones(len(t),bool);positions={}
    for n in names:
        positions[n],ok=interpolate(tracks[n],t);mask &=ok
    assert mask.sum()>100 and mask.sum()>=.9*np.sum((t>=max(tracks[n][0,0] for n in names))&(t<=min(tracks[n][-1,0] for n in names)))
    return dict(samples=int(mask.sum()),span_s=float(np.ptp(t[mask])),metrics={n:metric(positions[n][mask],ref[mask,1:4],t[mask]) for n in names})
r=dict(full_local=evaluate(['lio','local']),common_global=evaluate(list(tracks)) if 'global' in tracks else None,reference_pose_frame_verified=False,pose_origin='native output positions; no lever-arm correction',absolute_geographic_metrics=False,diagnostic_only=True,promotion=False,quaternion_norm={n:dict(min=float(np.min(np.linalg.norm(a[:,4:8],axis=1))),max=float(np.max(np.linalg.norm(a[:,4:8],axis=1)))) for n,a in tracks.items()})
Path('evidence/fusion-accuracy.json').write_text(json.dumps(r,indent=2));print(json.dumps(r))
