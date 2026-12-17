#!/usr/bin/env python3
"""Verify frozen map, fit gravity-aligned map-to-ENU from mapping session GNSS only."""
import pathlib,hashlib,json,math,yaml
import numpy as np
P=pathlib.Path("prior_product"); O=pathlib.Path("evidence/run14c")
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
m=json.loads((P/'map_manifest.json').read_text())
assert m['map_id']=='rtk_slam_construction_seq1_lio_v1' and m['native_relocation_load_pass']
assert not m['uses_gnss_in_mapping'] and not m['uses_query_data']
assert m['lab_commit']=='f33beef89108dbe4a214bcb35ff39a586d488d48'
assert m['map_sha256']=='cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5'==digest(P/'map.pcd')
assert m['trajectory_sha256']==digest(P/'mapping_imu.tum') and m['config_sha256']==digest(P/'mapping.yaml')
(O/'source_map_manifest.json').write_text(json.dumps(m,indent=2)+'\n')
def rot(q,v):
    q=q/np.linalg.norm(q,axis=-1,keepdims=True)
    a=q[...,:3]; b=q[...,3:4]
    return v+2*np.cross(a,np.cross(a,v)+b*v)
def ecef(llh):
    llh=np.asarray(llh); lat,lon=np.deg2rad(llh[...,0]),np.deg2rad(llh[...,1]);h=llh[...,2]
    a=6378137.;e2=6.69437999014e-3; N=a/np.sqrt(1-e2*np.sin(lat)**2)
    return np.stack(((N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),(N*(1-e2)+h)*np.sin(lat)),axis=-1)
def enu(llh,origin):
    la,lo=np.deg2rad(origin[:2])
    R=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return (ecef(llh)-ecef(origin))@R.T
def nearest(ts, query):
    i=np.clip(np.searchsorted(ts,query),1,len(ts)-1)
    return np.where(abs(ts[i]-query)<abs(ts[i-1]-query),i,i-1)
def yawfit(x,y,w):
    w=w/w.sum(); xc=(w[:,None]*x).sum(axis=0);yc=(w[:,None]*y).sum(axis=0)
    z=x-xc;v=y-yc
    a=np.sum(w*(z[:,0]*v[:,0]+z[:,1]*v[:,1]));b=np.sum(w*(z[:,0]*v[:,1]-z[:,1]*v[:,0]))
    yaw=np.arctan2(b,a);c,s=np.cos(yaw),np.sin(yaw)
    R=np.array([[c,-s,0],[s,c,0],[0,0,1]])
    return yaw,R,yc-R@xc
def main():
    traj=np.loadtxt(P/'mapping_imu.tum'); src=np.loadtxt("data/eval/data/construction_seq1/rtk.txt")
    fixed=src[src[:,4]==4]; origin=fixed[0,1:4]
    idx=nearest(traj[:,0],fixed[:,0]); dt=abs(traj[idx,0]-fixed[:,0]); valid=dt<=.065
    fixed=fixed[valid]; idx=idx[valid]; dt=dt[valid]
    lever=np.array(yaml.safe_load(open('config/rtk_slam/experiment.yaml'))['frames']['t_imu_antenna_m'])
    x=traj[idx,1:4]+rot(traj[idx,4:8],lever); y=enu(fixed[:,1:4],origin)
    span=float(np.linalg.norm(np.ptp(x[:,:2],axis=0)))
    assert len(x)>=100 and span>=10,(len(x),span)
    # Equal temporal sample weighting, Huber IRLS on 3D training residuals; do not use query truth.
    w=np.ones(len(x))
    for i in range(12):
        yaw,R,t=yawfit(x,y,w); d=np.linalg.norm(x@R.T+t-y,axis=1)
        w=np.minimum(1.,.5/np.maximum(d,1e-9))
    yaw,R,t=yawfit(x,y,w); residual=x@R.T+t-y
    fit={'source':'Seq1 RTK fixed only, map IMU trajectory plus antenna lever','map_sha256':m['map_sha256'],'origin_llh':origin.tolist(),'yaw_deg':float(np.rad2deg(yaw)),'R_enu_map':R.tolist(),'t_enu_map_m':t.tolist(),'pairs':len(x),'span_m':span,'max_pair_dt_s':float(dt.max()),'train_rmse_3d_m':float(np.sqrt(np.mean(np.sum(residual**2,axis=1)))),'train_rmse_xy_m':float(np.sqrt(np.mean(np.sum(residual[:,:2]**2,axis=1)))),'train_rmse_z_m':float(np.sqrt(np.mean(residual[:,2]**2))),'train_median_m':float(np.median(np.linalg.norm(residual,axis=1))),'query_data_used_for_calibration':False,'fit_type':'4DoF Huber 0.5m, frozen before query replay'}
    (O/'map_enu_calibration.json').write_text(json.dumps(fit,indent=2)+'\n'); print(json.dumps(fit,indent=2))
    # Query first GNSS only validates same-position hypothesis; heading is a mapping-session prior.
    query=np.loadtxt('data/eval/data/construction_seq2/rtk.txt',max_rows=1,ndmin=2)[0]
    first=src[0]; assert first[4]==query[4]==4
    delta=enu(query[1:4],first[1:4]); assert np.linalg.norm(delta)<.5,delta
    q=traj[0,4:8]; q=q/np.linalg.norm(q); yaw0=np.rad2deg(np.arctan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2)))
    seed=[*traj[0,1:4].tolist(),0.,0.,float(yaw0)]
    s={'policy':'same-start mapping first IMU pose + yaw; native IMU roll/pitch + NDT/ICP refine','initial_pose_xyz_rpy_deg':seed,'startup_fixed_difference_enu_m':delta.tolist(),'mapping_pose_timestamp':float(traj[0,0]),'query_first_rtk_timestamp':float(query[0]),'query_truth_used':False,'yaw_assumed_not_measured':True}
    (O/'initial_hypothesis.json').write_text(json.dumps(s,indent=2)+'\n');print(json.dumps(s,indent=2))
    cfg=yaml.safe_load((P/'mapping.yaml').read_text()); p=cfg['/**']['ros__parameters']
    p.update({'lio.map.save_map':False,'lio.map.save_map_dir':'run14c-map','lio.map.map_name':'map.pcd','lio.relocation.update_map':False,'lio.relocation.init_pose':seed,'lio.output.map':False})
    (O/'localization.yaml').write_text(yaml.safe_dump(cfg))
if __name__=='__main__':main()
