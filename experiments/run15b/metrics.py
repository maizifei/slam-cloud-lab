import csv,json,sys
from pathlib import Path
import numpy as np
import rosbag
from tf.transformations import quaternion_matrix,euler_matrix,quaternion_from_matrix
d=Path(sys.argv[1]);mode=sys.argv[2]
frames=json.loads((d/"static_frames.json").read_text())
def transform(j):
    x=frames[j]; T=euler_matrix(*x["rpy"]); T[:3,3]=x["xyz"]; return T
T_B_I=transform("imu_joint")
T_B_L=transform("base_to_lidar_parent")@transform("lidar_parent_to_lidar")
topics={"lio":"/compslam_lio/odometry","leg":"/state_estimator/odometry","hf_world":"/holistic_fusion/est_odometry_world_imu","hf_odom":"/holistic_fusion/est_odometry_odom_imu","hf_opt":"/holistic_fusion/opt_odometry_world_imu"}
pose={k:[] for k in topics};counts={};imu=[]
with rosbag.Bag(str(d/"replay.bag")) as bag:
    for topic,msg,record in bag.read_messages():
        counts[topic]=counts.get(topic,0)+1
        if topic=="/sensors/imu":imu.append(msg.header.stamp.to_sec())
        for k,v in topics.items():
            if topic!=v:continue
            p=msg.pose.pose.position;q=msg.pose.pose.orientation
            a=np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w],float)
            if not np.all(np.isfinite(a)) or np.linalg.norm(a[3:])<1e-6:raise ValueError("Invalid pose "+topic)
            T=quaternion_matrix(a[3:]);T[:3,3]=a[:3]
            if k=="lio": T=T@np.linalg.inv(T_B_L)
            if k.startswith("hf_"):T=T@np.linalg.inv(T_B_I)
            pose[k].append((msg.header.stamp.to_sec(),T,msg.header.frame_id,msg.child_frame_id))
summary={"mode":mode,"reference":"NONE: no independent GT; no absolute accuracy claim","counts":counts,"trajectory":{},"consistency_only":{}}
for k,rows in pose.items():
    rows.sort(key=lambda r:r[0])
    with (d/(k+"_base.csv")).open("w") as f:
        w=csv.writer(f);w.writerow(["t","x","y","z","qx","qy","qz","qw","source_parent","source_child"])
        for t,T,p,c in rows:w.writerow([f"{t:.9f}",*T[:3,3],*quaternion_from_matrix(T),p,c])
    if len(rows)<2:summary["trajectory"][k]={"count":len(rows)};continue
    t=np.array([r[0] for r in rows]);p=np.array([r[1][:3,3] for r in rows])
    dt=np.diff(t);step=np.linalg.norm(np.diff(p,axis=0),axis=1);valid=dt>1e-6
    summary["trajectory"][k]={"count":len(rows),"span_s":float(t[-1]-t[0]),"median_rate_hz":float(1/np.median(dt[valid])) if np.any(valid) else None,"duplicates":int(np.sum(~valid)),"path_m":float(step.sum()),"max_step_m":float(step.max()),"frame_pairs":sorted({(r[2],r[3]) for r in rows})}
for k in ("hf_world","hf_odom","hf_opt"):
    for ref in ("lio","leg"):
        a=pose[k];b=pose[ref]
        if len(a)<3 or len(b)<3:continue
        times=np.array([r[0] for r in a]);src=[];dst=[];offsets=[]
        for t,T,_,_ in b:
            i=np.searchsorted(times,t);cand=[j for j in (i-1,i) if 0<=j<len(a)]
            j=min(cand,key=lambda j:abs(times[j]-t))
            if abs(times[j]-t)>.05:continue
            src.append(a[j][1][:3,3]);dst.append(T[:3,3]);offsets.append(abs(times[j]-t))
        if len(src)<3:continue
        X=np.array(src);Y=np.array(dst);xc=X.mean(0);yc=Y.mean(0)
        U,_,Vt=np.linalg.svd((X-xc).T@(Y-yc));R=Vt.T@np.diag([1,1,np.linalg.det(Vt.T@U.T)])@U.T
        errors=np.linalg.norm((X-xc)@R.T+yc-Y,axis=1)
        summary["consistency_only"][k+"_vs_"+ref]={"pairs":len(X),"reference_samples":len(b),"association_max_s":max(offsets),"full_SE3_aligned_position_RMSE_m":float(np.sqrt(np.mean(errors**2))),"p95_m":float(np.percentile(errors,95))}
span=max(imu)-min(imu) if len(imu)>1 else 0
summary["imu_span_s"]=span
summary["runtime_gate"]=all(summary["trajectory"].get(k,{}).get("span_s",0)>=.65*span and len(pose[k])>=20 for k in ("hf_world","hf_odom","hf_opt")) and span>=5
(d/"metrics.json").write_text(json.dumps(summary,indent=2))
print(json.dumps(summary,indent=2))
if not summary["runtime_gate"]:raise SystemExit("Runtime gate failed: inspect initialization/coverage/logs")
