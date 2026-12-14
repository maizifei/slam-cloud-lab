"""Inspect actual ROS1 data; normalize short ROS2 sample without declaring unknown GNSS fixed."""
import csv, json, math, pathlib, statistics, re, sys, zipfile, shutil, hashlib
from collections import Counter
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg
ROOT=pathlib.Path("evidence/run13a"); ROOT.mkdir(parents=True,exist_ok=True)
DATA=pathlib.Path("msn_data")
def ns(s): return int(s.sec)*10**9+int(s.nanosec)
def vec(v): return [float(v.x),float(v.y),float(v.z)]
def stat(xs):
    return {"n":len(xs),"min":min(xs),"median":statistics.median(xs),"max":max(xs)} if xs else {"n":0}
def extract():
    for p in [x for x in DATA.rglob("*") if x.is_file() and zipfile.is_zipfile(x)]:
        with zipfile.ZipFile(p) as z:
            members=[i for i in z.infolist() if not i.is_dir()]
            (ROOT/"archive_members.json").write_text(json.dumps([{"name":i.filename,"size":i.file_size} for i in members],indent=2))
            bags=[i for i in members if i.filename.lower().endswith(".bag")]
            bags.sort(key=lambda i: (not bool(re.search(r"open.?sky[_ -]?0?1",i.filename,re.I)),i.file_size))
            chosen=bags[:1]+[i for i in members if i.file_size<=20*1024**2 and re.search(r"\.(txt|csv|yaml|yml|json|pos|ubx|nmea|obs|nav|conf|ini|md|tum|gt)$",i.filename,re.I)][:80]
            for i in chosen:
                dst=(p.parent/"extracted"/i.filename)
                if not dst.resolve().is_relative_to((p.parent/"extracted").resolve()): raise ValueError("unsafe archive path")
                if i.file_size>15*1024**3 or shutil.disk_usage(DATA).free<i.file_size+12*1024**3: continue
                dst.parent.mkdir(parents=True,exist_ok=True)
                with z.open(i) as src,dst.open("wb") as out:shutil.copyfileobj(src,out,1024**2)

def audit(p):
    store=get_typestore(Stores.ROS1_NOETIC)
    ros2=get_typestore(Stores.ROS2_JAZZY)
    ros2.register(get_types_from_msg("""uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line""","livox_ros_driver2/msg/CustomPoint"))
    ros2.register(get_types_from_msg("""std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver2/CustomPoint[] points""","livox_ros_driver2/msg/CustomMsg"))
    report={"source":str(p),"topics":[],"streams":{},"errors":[],"gnss_quality":"unknown","reference_usable":False}
    out=pathlib.Path("msn_normalized_preview")
    with AnyReader([p],default_typestore=store) as reader:
        report["bag_duration_s"]=reader.duration*1e-9
        report["topics"]=[{"topic":c.topic,"type":c.msgtype,"count":c.msgcount,"definition":c.msgdef.data} for c in reader.connections]
        selected=[c for c in reader.connections if re.search(r"(lidar|pointcloud2|imu|adis|bmi|gps|gnss|zedf9p|truth|mocap|vicon|ins|rtk|xw|navsat)",c.topic+" "+c.msgtype,re.I) and not re.search(r"image|camera",c.msgtype,re.I)]
        streams={}; gnss=[]; imu={}; lidar={}; preview_counts=Counter(); expected=Counter(); errors=Counter(); connections={}; native_pc={}
        # Raw-message conversion uses embedded definitions. ROS1 and ROS2 timestamps remain intact.
        with Writer(out,version=9) as writer:
            for c,t,raw in reader.messages(connections=selected):
                d=streams.setdefault(c.topic,{"n":0,"first":None,"last":None,"nonmonotonic":0,"dt":[],"record_minus_header_s":[],"fields":None})
                d["n"]+=1
                try:
                    m=reader.deserialize(raw,c.msgtype)
                    h=getattr(m,"header",None); ts=ns(h.stamp) if h else int(t)
                    if d["first"] is None:d["first"]=ts
                    if d["last"] is not None:
                        dt=(ts-d["last"])*1e-9;d["dt"].append(dt);d["nonmonotonic"]+=int(dt<=0)
                    d["last"]=ts
                    if h:d["record_minus_header_s"].append((t-ts)*1e-9)
                    if d["fields"] is None:d["fields"]=list(m.__dataclass_fields__)
                    islidar=hasattr(m,"points") and hasattr(m,"point_num")
                    isimu=hasattr(m,"linear_acceleration") and hasattr(m,"angular_velocity")
                    isgnss=hasattr(m,"latitude") and hasattr(m,"longitude")
                    ispc=c.msgtype=="sensor_msgs/msg/PointCloud2"
                    if ispc:
                        x=native_pc.setdefault(c.topic,{"fields":[{"name":f.name,"offset":f.offset,"datatype":f.datatype,"count":f.count} for f in m.fields],"point_step":m.point_step,"frames":0,"points":[],"bad_payload":0})
                        x["frames"]+=1;x["points"].append(int(m.width)*int(m.height));x["bad_payload"]+=int(len(m.data)!=int(m.row_step)*int(m.height))
                    if islidar:
                        s=lidar.setdefault(c.topic,{"frames":0,"empty":0,"count_mismatch":0,"offset_max_ns":[],"timebase_minus_header_ns":[]})
                        s["frames"]+=1;s["empty"]+=int(len(m.points)==0);s["count_mismatch"]+=int(m.point_num!=len(m.points))
                        if m.points:s["offset_max_ns"].append(max(int(x.offset_time) for x in m.points))
                        if hasattr(m,"timebase"):s["timebase_minus_header_ns"].append(int(m.timebase)-ts)
                    if isimu:
                        s=imu.setdefault(c.topic,{"acc_norm":[],"gyro_norm":[]})
                        s["acc_norm"].append(math.sqrt(sum(x*x for x in vec(m.linear_acceleration))))
                        s["gyro_norm"].append(math.sqrt(sum(x*x for x in vec(m.angular_velocity))))
                    if isgnss:
                        v={"topic":c.topic,"stamp_ns":ts}
                        for f in ("latitude","longitude","height","altitude","valid","filter_en","fix_type","fixType","carrSoln","status","position_covariance_type","hAcc","vAcc"):
                            if hasattr(m,f):
                                x=getattr(m,f)
                                if f=="status" and hasattr(x,"status"):x=x.status
                                if isinstance(x,(bool,int,float,np.number)):v[f]=x.item() if hasattr(x,"item") else x
                        if hasattr(m,"position_covariance"):v["position_covariance"]=list(map(float,m.position_covariance))
                        gnss.append(v)
                    # Preview first 20 seconds, only native LiDAR/IMU schema. External custom IMUs are audited, not silently substituted.
                    if t-reader.start_time<=20*10**9 and (islidar or ispc or isimu or isgnss) and h:
                        expected[c.topic]+=1
                        T=ros2.types
                        head=T["std_msgs/msg/Header"](T["builtin_interfaces/msg/Time"](int(h.stamp.sec),int(h.stamp.nanosec)),str(h.frame_id))
                        if islidar:
                            if not m.points or m.point_num!=len(m.points):raise ValueError("invalid Livox frame")
                            typ="livox_ros_driver2/msg/CustomMsg"
                            points=[T["livox_ros_driver2/msg/CustomPoint"](int(q.offset_time),float(q.x),float(q.y),float(q.z),int(q.reflectivity),int(q.tag),int(q.line)) for q in m.points]
                            msg=T[typ](head,int(m.timebase),int(m.point_num),int(m.lidar_id),np.asarray(m.rsvd,dtype=np.uint8),points)
                            target="/rtk/livox_lidar"
                        elif ispc:
                            typ="sensor_msgs/msg/PointCloud2"
                            if len(m.data)!=int(m.row_step)*int(m.height):raise ValueError("bad PointCloud2 payload")
                            fields=[T["sensor_msgs/msg/PointField"](str(f.name),int(f.offset),int(f.datatype),int(f.count)) for f in m.fields]
                            msg=T[typ](head,int(m.height),int(m.width),fields,bool(m.is_bigendian),int(m.point_step),int(m.row_step),np.asarray(m.data,dtype=np.uint8),bool(m.is_dense))
                            target="/msn/lidar_pointcloud2"
                        elif isimu:
                            # Preserve original units/axes pending calibration; never route this to the live HF IMU topic.
                            typ="sensor_msgs/msg/Imu"
                            vec3=lambda v:T["geometry_msgs/msg/Vector3"](*vec(v))
                            q=m.orientation
                            msg=T[typ](head,T["geometry_msgs/msg/Quaternion"](float(q.x),float(q.y),float(q.z),float(q.w)),np.asarray(m.orientation_covariance,dtype=np.float64),vec3(m.angular_velocity),np.asarray(m.angular_velocity_covariance,dtype=np.float64),vec3(m.linear_acceleration),np.asarray(m.linear_acceleration_covariance,dtype=np.float64))
                            target="/msn/imu_candidate"+c.topic
                        else:
                            typ="sensor_msgs/msg/NavSatFix"
                            # Valid position != RTK fixed; mark quality unknown, no fabricated covariance.
                            status=0 if bool(getattr(m,"valid",False)) else -1
                            msg=T[typ](head,T["sensor_msgs/msg/NavSatStatus"](status,0),float(m.latitude),float(m.longitude),float(getattr(m,"height",getattr(m,"altitude",float("nan")))),np.zeros(9,dtype=np.float64),0)
                            target="/msn/gnss_unclassified"+c.topic
                        if c.id not in connections:connections[c.id]=writer.add_connection(target,typ,typestore=ros2)
                        writer.write(connections[c.id],t,ros2.serialize_cdr(msg,typ));preview_counts[c.topic]+=1
                except Exception as e:
                    errors[c.topic]+=1
                    if len(report["errors"])<30:report["errors"].append({"topic":c.topic,"error":type(e).__name__+": "+str(e)[:160]})
        for d in streams.values():
            d["dt"]=stat(d["dt"]);d["record_minus_header_s"]=stat(d["record_minus_header_s"])
        report["streams"]=streams
        report["lidar"]={k:{x:stat(y) if isinstance(y,list) else y for x,y in v.items()} for k,v in lidar.items()}
        report["imu"]={k:{x:stat(y) for x,y in v.items()} for k,v in imu.items()}
        report["pointcloud2"]={k:{x:stat(y) if x=="points" else y for x,y in v.items()} for k,v in native_pc.items()}
        report["preview_counts"]=dict(preview_counts)
        report["preview_expected"]=dict(expected)
        report["error_counts"]=dict(errors)
        report["preview_pass"]=bool(expected) and expected==preview_counts and not errors
        report["gnss_fields"]=sorted(set().union(*(x.keys() for x in gnss))) if gnss else []
        report["gnss_valid_counts"]=dict(Counter(str(x.get("valid","absent")) for x in gnss))
        report["gnss_fix_status_counts"]=dict(Counter(str(x.get("status",x.get("carrSoln",x.get("fix_type","absent")))) for x in gnss))
        with (ROOT/"gnss_raw.jsonl").open("w") as f:
            for row in gnss:f.write(json.dumps(row)+"\n")
    (ROOT/"bag_audit.json").write_text(json.dumps(report,indent=2))
    if not report["preview_pass"]:raise RuntimeError("ROS2 preview count mismatch or parse error; evidence retained")
    return report

def main():
    extract()
    from sidecar import run
    run(DATA)
    files=[]
    for p in DATA.rglob("*"):
        if not p.is_file():continue
        item={"path":str(p),"bytes":p.stat().st_size}
        if p.suffix.lower() in (".txt",".csv",".yaml",".yml",".json",".pos",".conf",".ini",".md",".tum",".gt",".25o",".nav",".rnx"):
            # Read field/header samples only; keep candidate ground truth segregated from estimator.
            with p.open("rb") as f:item["preview"]=f.read(4096).decode("utf-8",errors="replace")
        files.append(item)
    (ROOT/"local_manifest.json").write_text(json.dumps(files,indent=2))
    bags=[p for p in DATA.rglob("*.bag") if not zipfile.is_zipfile(p)]
    if not bags:raise SystemExit("No ROS1 bag; see download manifest")
    bags.sort(key=lambda p: (not "01_0705_outdoor_open-sky" in str(p),p.stat().st_size))
    r=audit(bags[0]); print("audited",r["source"],"topics",len(r["topics"]),"preview",r["preview_counts"])
if __name__=="__main__":main()
