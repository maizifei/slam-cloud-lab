#!/usr/bin/env python3
"""Make header-only scan-start adapter for existing relative-seconds decoder.
Raw IMU CDR is bit-identical; no invented point times or GNSS input."""
import bisect,csv,hashlib,json,math,shutil,sqlite3,statistics,sys
from pathlib import Path
import numpy as np
import yaml
from rclpy.serialization import deserialize_message,serialize_message
from sensor_msgs.msg import PointCloud2,Imu
RAW,QUAL,OUT=map(Path,sys.argv[1:])
OUT.mkdir(parents=True,exist_ok=True)
def sha(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda:f.read(1024*1024),b""):h.update(b)
    return h.hexdigest()
assert sha(QUAL/"slice-audit.json")=="13ebe0f658595d285d579598b4085a14f324c3f432095dbf0f519ed9aa56969c"
a=json.loads((QUAL/"slice-audit.json").read_text())
assert a["slice_gate"] and not a["physical_calibration_gate"]
assert a["bag_sha256"]==sha(RAW/"raw_slice.db3")
assert a["imu_exact_da_matches"]==6000
assert len(a["nominal_urdf_candidates"])==1
lidar=a["selected_lidar"];imu="/vehicle_8/novatel_top/rawimux"
src=sqlite3.connect((RAW/"raw_slice.db3").resolve().as_uri()+"?mode=ro&immutable=1",uri=True)
dest=OUT/"prepared";shutil.copytree(RAW,dest)
db=sqlite3.connect(dest/"raw_slice.db3")
topics={n:(i,t) for i,n,t in src.execute("SELECT id,name,type FROM topics")}
li,lt=topics[lidar];ii,it=topics[imu]
assert lt=="sensor_msgs/msg/PointCloud2" and it=="sensor_msgs/msg/Imu"
def ns(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def vals(m):
    v=m.linear_acceleration;w=m.angular_velocity;return [v.x,v.y,v.z,w.x,w.y,w.z]
imus=[];h=hashlib.sha256()
for i,t,z in src.execute("SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",(ii,)):
    m=deserialize_message(z,Imu);imus.append((ns(m),vals(m)))
    assert m.header.frame_id=="imu_link" and np.isfinite(vals(m)).all()
    h.update(z)
assert len(imus)==8000
with (OUT/"imu-timing.csv").open("w",newline="") as f:
    w=csv.writer(f);w.writerow(["stamp_ns"]);w.writerows((stamp,) for stamp,_ in imus)
ts=[i[0] for i in imus];assert all(y>x for x,y in zip(ts,ts[1:]))
rows=[];drops=[];last_end=None
with (OUT/"scan-timing.csv").open("w",newline="") as f:
    w=csv.writer(f);w.writerow(["id","bag_ns","raw_header_ns","adapted_start_ns","native_valid_end_ns","span_s","raw_points","valid_points","retained"])
    for rid,bt,data in src.execute("SELECT id,timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",(li,)):
        m=deserialize_message(data,PointCloud2);end=ns(m)
        fields=[[x.name,x.offset,x.datatype,x.count] for x in m.fields]
        assert fields==a["lidar_fields"] and m.header.frame_id==a["lidar_frame"] and not m.is_bigendian
        assert m.row_step>=m.width*m.point_step and len(m.data)>=m.height*m.row_step
        def arr(k):
            off=next(x.offset for x in m.fields if x.name==k)
            return np.ndarray((m.height,m.width),dtype="<f4",buffer=memoryview(m.data),offset=off,strides=(m.row_step,m.point_step)).reshape(-1).astype(np.float64)
        times=arr("time");x,y,z=(arr(k) for k in ("x","y","z"))
        assert np.isfinite(times).all() and times[0]==0 and np.all(np.diff(times)>=0)
        span=float(times[-1]);assert .04<=span<=.05
        start=end-round(span*1e9)
        d2=x*x+y*y+z*z
        ok=np.isfinite(d2)&(d2>4.0)&(d2<14400.0)
        assert ok.sum()>=100
        endvalid=start+round(float(times[ok][-1])*1e9)
        # A causal frame-end hypothesis, consistent with recorded reception.
        assert end<=bt and (last_end is None or start>last_end)
        last_end=end
        keep=ts[0]<=start and end<=ts[-1]
        w.writerow([rid,bt,end,start,endvalid,span,len(times),int(ok.sum()),int(keep)])
        if not keep:
            drops.append(rid);db.execute("DELETE FROM messages WHERE id=?",(rid,));continue
        old=bytes(m.data)
        m.header.stamp.sec,m.header.stamp.nanosec=divmod(start,10**9)
        encoded=serialize_message(m)
        check=deserialize_message(encoded,PointCloud2)
        assert ns(check)==start and bytes(check.data)==old and check.header.frame_id==a["lidar_frame"]
        assert [[x.name,x.offset,x.datatype,x.count] for x in check.fields]==fields
        db.execute("UPDATE messages SET data=? WHERE id=?",(encoded,rid))
        rows.append((rid,end,start,endvalid))
db.commit()
assert len(rows)+len(drops)==794 and len(rows)>=780
assert len(drops)<=14
assert db.execute("PRAGMA quick_check").fetchone()[0]=="ok"
h2=hashlib.sha256()
for (z,) in db.execute("SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp",(ii,)):h2.update(z)
assert h.hexdigest()==h2.hexdigest()
count,first,last=db.execute("SELECT count(*),min(timestamp),max(timestamp) FROM messages").fetchone()
assert count==8000+len(rows)
meta=yaml.safe_load((dest/"metadata.yaml").read_text());j=meta["rosbag2_bagfile_information"]
j.update(message_count=count,duration={"nanoseconds":last-first},starting_time={"nanoseconds_since_epoch":first})
for q in j["topics_with_message_count"]:
    q["message_count"]=len(rows) if q["topic_metadata"]["name"]==lidar else 8000
if "files" in j:j["files"]=[{"path":"raw_slice.db3","starting_time":j["starting_time"],"duration":j["duration"],"message_count":count}]
(dest/"metadata.yaml").write_text(yaml.safe_dump(meta,sort_keys=False))
db.close();src.close()
# T_I_L transforms a LiDAR point into the estimator's RAW IMU coordinate system.
# Read official URDF candidate; README says R_FLU_raw=Rz(-90deg) for raw receiver.
T=np.array(a["nominal_urdf_candidates"][0]["T_I_L_candidate"],float)
assert np.allclose(T,np.array([[1,0,0,.736],[0,1,0,0],[0,0,1,.5908],[0,0,0,1]]),atol=1e-10)
R=np.array([[0,-1,0],[1,0,0],[0,0,1]],float)
cases={"urdf_identity":T.copy(),"raw_axes_rz90":T.copy()}
cases["raw_axes_rz90"][:3,:]=R@T[:3,:]
base=yaml.safe_load(Path("config/rtk_slam/super_lio.yaml").read_text())
for name,transform in cases.items():
    params=base["/**"]["ros__parameters"].copy()
    params.update({"lio.ros.lidar_topic":lidar,"lio.ros.imu_topic":imu,"lio.sensor.lidar_type":4,
      "lio.sensor.blind":2.0,"lio.sensor.maxrange":120.0,"lio.sensor.filter_rate":1,
      "lio.sensor.enable_downsample":True,"lio.sensor.voxel_fliter_size":0.5,
      "lio.extrinsic.lidar_imu":transform[:3,3].tolist()+transform[:3,:3].flatten(order="F").tolist(),
      "lio.extrinsic.odom_robo":[0.]*6,"lio.output.robot":False,"lio.output.map":False,"lio.map.save_map":False})
    (OUT/f"{name}.yaml").write_text(yaml.safe_dump({"/**":{"ros__parameters":params}},sort_keys=False))
qos={n:{"history":"keep_last","depth":500 if n==imu else 20,"reliability":"reliable","durability":"volatile"} for n in (lidar,imu)}
(OUT/"qos.yaml").write_text(yaml.safe_dump(qos))
first=np.array([x[1] for x in imus if x[0]<ts[0]+500_000_000])
report={"raw_bag_sha256":a["bag_sha256"],"adapted_bag_sha256":sha(dest/"raw_slice.db3"),"raw_imu_cdr_sha256":h.hexdigest(),
 "raw_imu_unchanged":True,"retained_clouds":len(rows),"dropped_boundary_cloud_ids":drops,"imu_count":8000,
 "interpretation":"raw header is scan end (strong numerical evidence, not a verified hardware clock contract); subtract recorded last relative time in seconds; all points and acquisition/reception CDR except header preserved",
 "native_decoder":"VELO32 relative float32 seconds; not asserting actual Velodyne device",
 "T_Iraw_L_hypotheses":{n:t.tolist() for n,t in cases.items()},"eigen_storage":"column major (M3 raw data constructor)",
 "initial_half_second_raw_acc_mean_m_s2":first[:,:3].mean(axis=0).tolist(),"initial_half_second_raw_gyro_mean_rad_s":first[:,3:].mean(axis=0).tolist(),
 "initial_half_second_raw_acc_std_m_s2":first[:,:3].std(axis=0).tolist(),"initial_half_second_raw_gyro_std_rad_s":first[:,3:].std(axis=0).tolist(),
 "replay_qos":"RELIABLE/VOLATILE on both sensors, matching cached R2R2 subscriber patch",
 "initial_half_second_gyro_norm_rad_s":float(np.linalg.norm(first[:,3:].mean(axis=0))),
 "dynamic_start_warning":True,"physical_calibration_gate":False,"independent_truth_gate":False}
(OUT/"adapter-contract.json").write_text(json.dumps(report,indent=2)+"\n");print(json.dumps(report,indent=2))
