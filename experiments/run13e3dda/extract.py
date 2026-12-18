#!/usr/bin/env python3
"""D-D-A: lossless selected-stream CDR slice and timing/calibration qualification.
No fabricated point timestamps, sensor conversion, or LIO accuracy claim."""
import argparse,bisect,collections,copy,csv,hashlib,json,math,sqlite3,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"run13e3c2"))
import full as f
c,b=f.c,f.b
START,END,CHUNK=72,136,4
MAX_SLICE=768*1024**2
b.BLOCK=1024*1024
b.MAX_BYTES=2560*1024**2
b.MAX_REQUESTS=3200
b.MAX_SECONDS=1500
CACHE_BLOCKS=192
class BoundedSource(b.RangeSource):
    def block(self,start):
        if start in self.cache:
            self.cache.move_to_end(start);return self.cache[start]
        data=self.fetch(start,min(start+b.BLOCK,self.size)-1)
        self.cache[start]=data
        if len(self.cache)>CACHE_BLOCKS:self.cache.popitem(last=False)
        return data
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def hash_stream(p):
    h=hashlib.sha256()
    with p.open("rb") as f:
        for v in iter(lambda:f.read(1024*1024),b""):h.update(v)
    return h.hexdigest()
def stamp_ns(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
types={1:"i1",2:"u1",3:"i2",4:"u2",5:"i4",6:"u4",7:"f4",8:"f8"}
def cloud_arrays(m):
    w,h,step,row=map(int,(m.width,m.height,m.point_step,m.row_step))
    if w<=0 or h<=0 or step<=0 or row<w*step or len(m.data)<h*row:raise ValueError("invalid PC2 dimensions")
    fields={str(x.name):x for x in m.fields}
    if len(fields)!=len(m.fields) or not all(k in fields for k in ("x","y","z")):raise ValueError("missing/duplicate XYZ")
    values={}
    for name,field in fields.items():
        if int(field.count)!=1 or int(field.datatype) not in types:continue
        dt=np.dtype((">" if m.is_bigendian else "<")+types[int(field.datatype)])
        off=int(field.offset)
        if off<0 or off+dt.itemsize>step:raise ValueError("point field out of bounds")
        if name in ("x","y","z") or "time" in name.lower() or name.lower() in ("t","stamp","offset"):
            values[name]=np.ndarray((h,w),dtype=dt,buffer=m.data,offset=off,strides=(row,step)).reshape(-1)
    if not all(k in values for k in ("x","y","z")):raise ValueError("unsupported XYZ field layout")
    return fields,values
def cloud_audit(m,bag):
    fields,v=cloud_arrays(m);ns=stamp_ns(m)
    xyz=np.isfinite(v["x"])&np.isfinite(v["y"])&np.isfinite(v["z"])
    n=int(xyz.size);finite=int(xyz.sum())
    if finite<100:raise ValueError("too few finite XYZ points")
    times={}
    for k,arr in v.items():
        if k in ("x","y","z"):continue
        arr=np.asarray(arr,dtype=np.float64);a=arr[np.isfinite(arr)&xyz]
        if a.size==0:times[k]={"valid":0};continue
        lo,hi=float(a.min()),float(a.max());span=hi-lo
        cand=[]
        for unit,sc in (("s",1.),("ms",1e-3),("us",1e-6),("ns",1e-9)):
            if .001<=span*sc<=.5:
                cand.append({"unit_hypothesis":unit,"span_s":span*sc,"min_minus_header_s":lo*sc-ns/1e9,
                    "max_minus_header_s":hi*sc-ns/1e9,"min_relative_s":lo*sc,"max_relative_s":hi*sc})
        times[k]={"valid":int(a.size),"min":lo,"max":hi,"span_raw":span,"negative_steps":int(np.count_nonzero(np.diff(a)<0)),
                  "plausible_duration_hypotheses":cand}
    return {"bag_ns":bag,"header_ns":ns,"frame":m.header.frame_id,"points":n,"finite_xyz":finite,
            "width":int(m.width),"height":int(m.height),"point_step":int(m.point_step),"row_step":int(m.row_step),
            "big_endian":bool(m.is_bigendian),"fields":[[str(x.name),int(x.offset),int(x.datatype),int(x.count)] for x in m.fields],
            "point_time":times}
def origin(j):
    o=j.find("origin");xyz=[0.,0.,0.] if o is None else list(map(float,o.get("xyz","0 0 0").split()))
    r,p,y=[0.,0.,0.] if o is None else list(map(float,o.get("rpy","0 0 0").split()))
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    T=np.eye(4);T[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    T[:3,3]=xyz;return T
def geometry(repo,imu_frame,lidar_frame):
    out=[]
    for p in sorted((repo/"racecar_utils/urdf").glob("*.urdf")):
        root=ET.parse(p).getroot();links={v.get("name") for v in root.findall("link")}
        if not {imu_frame,lidar_frame}<=links:continue
        edges={j.find("child").get("link"):j for j in root.findall("joint")}
        def chain(frame):
            T=np.eye(4);seen=set();names=[]
            while frame in edges:
                if frame in seen:raise ValueError("URDF cycle")
                seen.add(frame);j=edges[frame]
                if j.get("type")!="fixed":return frame,T,names
                T=origin(j)@T;names.append(j.get("name"));frame=j.find("parent").get("link")
            return frame,T,names
        ri,A,ai=chain(imu_frame);rl,B,al=chain(lidar_frame)
        if ri==rl:
            out.append({"file":str(p.relative_to(repo)),"sha256":sha(p),"common_ancestor":ri,
                "imu_chain":ai,"lidar_chain":al,"T_I_L_candidate":(np.linalg.inv(A)@B).tolist(),
                "scope":"URDF nominal candidate only; actual rig and receiver IMU provenance not confirmed"})
    return out
def compare_imu(imu,reference,anchor):
    base=f.utc(anchor)
    lut={tuple(float(x[k]) for k in ("time_s","bag_time_s")):tuple(float(x[k]) for k in ("ax","ay","az","wx","wy","wz")) for x in reference}
    matched=0
    for header,bag,v in imu:
        key=(header-base+1.,bag/1e9-base+1.)
        if key in lut:
            if lut[key]!=v:raise ValueError("D-A IMU sample mismatch")
            matched+=1
    if matched!=len(reference):raise ValueError(f"exact D-A IMU overlap incomplete {matched}/{len(reference)}")
    return matched
def main():
    p=argparse.ArgumentParser();p.add_argument("--repo",type=Path,required=True);p.add_argument("--out",type=Path,required=True)
    p.add_argument("--da",type=Path,required=True);p.add_argument("--dcr",type=Path,required=True)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    report={"run":"Run13-E3-D-D-A","source":c.OBJ,"window_s":[START,END],"focus_s":[84,132],
        "slice_gate":False,"native_super_lio_gate":False,"physical_calibration_gate":False,
        "independent_truth_gate":False,"scope":"Actual raw lidar and IMU extraction; no deskew semantics guessed, no LIO trajectory produced"}
    src=db=vfs=dst=None;bagdir=a.out/"raw_slice";dbpath=bagdir/"raw_slice.db3"
    try:
        for folder,name,digest in [(a.da,"imu.csv","b42be69a85f467026684eb26bbad62ff919b0b89d1a600bedfc02ba2a632030f"),
          (a.da,"extract.json","8cb1518818b71998c5fc078f05db91054129a3c3ba01e03512603987acaa7a31"),
          (a.dcr,"dc-result.json","03bf3b68ff4d212a004d88120086a71cf676bab4d660d4227432f75a3343e267")]:
            if sha(folder/name)!=digest:raise ValueError("prior evidence hash mismatch "+name)
        da=json.loads((a.da/"extract.json").read_text());dcr=json.loads((a.dcr/"dc-result.json").read_text())
        assert da["source"]==c.OBJ and da["extract_gate"] and dcr["causal_gate_audit"] and dcr["sigma_contract_gate"]
        ref=list(csv.DictReader((a.da/"imu.csv").open()))
        raw=b.small(b.url(c.META))
        if hashlib.sha256(raw).hexdigest()!=c.META_SHA:raise ValueError("metadata changed")
        (a.out/"source-metadata.yaml").write_bytes(raw)
        meta=yaml.safe_load(raw);info,tdefs=b.topic_defs(raw)
        imu_name="/vehicle_8/novatel_top/rawimux"
        candidates=sorted(k for k,v in tdefs.items() if k.startswith("/vehicle_8/") and "luminar" in k.lower() and v["type"]=="sensor_msgs/msg/PointCloud2" and v["count"])
        front=[k for k in candidates if "front" in k.lower()]
        lidar_name=front[0] if len(front)==1 else candidates[0] if len(candidates)==1 else None
        report["lidar_candidates"]=candidates;report["selected_lidar"]=lidar_name
        report["reference_topic_inventory"]={k:v for k,v in tdefs.items() if any(w in k.lower() for w in ("odom","pose","ins","bestgnsspos","tf"))}
        if lidar_name is None:raise ValueError("front lidar not unambiguous")
        wanted={lidar_name:"sensor_msgs/msg/PointCloud2",imu_name:"sensor_msgs/msg/Imu"}
        ts=f.b.make_store(a.repo);src=BoundedSource(c.OBJ);db,vfs=b.connection(src,"e3dda")
        spec={tid:(name,kind) for tid,name,kind in db.execute("SELECT id,name,type FROM topics") if name in wanted}
        assert len(spec)==2 and all(wanted[n]==k for n,k in spec.values())
        # Replicate the source topics/messages schemas and selected CDR bytes verbatim.
        bagdir.mkdir();dst=sqlite3.connect(dbpath)
        for table in ("topics","messages"):
            schema=list(db.execute("SELECT sql FROM sqlite_master WHERE type='table' AND name=?",(table,)))
            assert len(schema)==1;dst.execute(schema[0][0])
        cols=list(db.execute("PRAGMA table_info(topics)"));report["topic_schema"]=[list(v) for v in cols]
        for tid in spec:
            row=list(db.execute("SELECT * FROM topics WHERE id=?",(tid,)))[0]
            dst.execute("INSERT INTO topics VALUES ("+",".join("?" for _ in row)+")",row)
        assert [x[1] for x in db.execute("PRAGMA table_info(messages)")]==["id","topic_id","timestamp","data"]
        imu=[];clouds=[];counts=collections.Counter();total_bytes=0;first_bag=None;last_bag=None
        serial_digest=hashlib.sha256()
        for offset in range(START,END,CHUNK):
            t0=c.START+offset*10**9;t1=t0+CHUNK*10**9
            indexed,_=b.index_ids(db,t0,t1)
            chosen=b.group_ids(db,indexed,{tid:30000 for tid in spec})
            merged=sorted((rowid,bag,tid) for tid,rows in chosen.items() for rowid,bag in rows)
            for rowid,bag,tid in merged:
                result=list(db.execute("SELECT topic_id,timestamp,data FROM messages WHERE id=?",(rowid,)))
                assert len(result)==1 and result[0][:2]==(tid,bag)
                data=result[0][2];total_bytes+=len(data)
                if total_bytes>MAX_SLICE:raise ValueError("lossless slice budget exceeded")
                name,kind=spec[tid];m=ts.deserialize_cdr(data,kind)
                if name==imu_name:
                    ns=stamp_ns(m);z=m.angular_velocity;v=m.linear_acceleration
                    vals=tuple(map(float,(v.x,v.y,v.z,z.x,z.y,z.z)))
                    if m.header.frame_id!="imu_link" or not all(math.isfinite(x) for x in vals):raise ValueError("invalid IMU")
                    imu.append((b.stamps(m,bag),bag,vals))
                else:clouds.append(cloud_audit(m,bag))
                dst.execute("INSERT INTO messages VALUES (?,?,?,?)",(rowid,tid,bag,data))
                serial_digest.update(f"{rowid},{tid},{bag},{len(data)}\n".encode());serial_digest.update(data)
                counts[name]+=1;first_bag=bag if first_bag is None else min(first_bag,bag);last_bag=bag if last_bag is None else max(last_bag,bag)
            dst.commit()
            report.update({"partial_counts":dict(counts),"cdr_bytes":total_bytes,"range_bytes":src.fetched,"range_requests":src.requests})
            b.save(a.out/"slice-audit.json",report)
            print(f"offset={offset}, counts={dict(counts)}, ranges={src.requests}, bytes={src.fetched}",flush=True)
        assert len(imu)>6000 and len(clouds)>100
        imu.sort();clouds.sort(key=lambda x:x["header_ns"]);ht=[v[0] for v in imu]
        assert all(y>x for x,y in zip(ht,ht[1:]))
        ct=[v["header_ns"] for v in clouds];assert all(y>x for x,y in zip(ct,ct[1:]))
        bracket=[]
        for v in clouds:
            t=v["header_ns"]/1e9;k=bisect.bisect_left(ht,t)
            if 0<k<len(ht):bracket.append((t-ht[k-1],ht[k]-t))
        focus=[v for v in clouds if c.START+84*10**9<=v["bag_ns"]<c.START+132*10**9]
        assert len(focus)>80 and len(bracket)>=.95*len(clouds)
        layout=collections.Counter(json.dumps(v["fields"]) for v in clouds)
        frames=collections.Counter(v["frame"] for v in clouds);assert len(frames)==1 and len(layout)==1
        header_delta=[(v["bag_ns"]-v["header_ns"])/1e6 for v in clouds]
        time_fields=collections.Counter(k for v in clouds for k,q in v["point_time"].items() if q["valid"]>0)
        report.update({"counts":dict(counts),"focus_cloud_count":len(focus),"imu_exact_da_matches":compare_imu(imu,ref,da["anchor_gps_epoch_ms"]),
          "imu_header_dt_s":b.describe([y-x for x,y in zip(ht,ht[1:])]),
          "lidar_header_dt_s":b.describe([(y-x)/1e9 for x,y in zip(ct,ct[1:])]),
          "lidar_bag_minus_header_ms":b.describe(header_delta),"lidar_header_imu_bracket_count":len(bracket),
          "lidar_header_imu_before_ms":b.describe([x*1000 for x,y in bracket]),"lidar_header_imu_after_ms":b.describe([y*1000 for x,y in bracket]),
          "lidar_fields":clouds[0]["fields"],"lidar_frame":clouds[0]["frame"],"point_time_fields_valid_frame_count":dict(time_fields),
          "nominal_urdf_candidates":geometry(a.repo,"imu_link",clouds[0]["frame"]),"serialized_order_sha256":serial_digest.hexdigest(),
          "cloud_time_semantics":"Numeric hypotheses only. No documented point clock/header convention proven here.",
          "next_gate":"Confirm point-time units/origin, scan-end convention and physical IMU/LiDAR transform; then adapt Super-LIO and replay. If absent, use a compatible source; do not fabricate per-point times."})
        b.save(a.out/"cloud-frames.json",clouds)
        dst.execute("CREATE INDEX timestamp_idx ON messages (timestamp ASC)");dst.commit()
        assert dst.execute("PRAGMA quick_check").fetchone()[0]=="ok"
        assert dict(dst.execute("SELECT topic_id,count(*) FROM messages GROUP BY topic_id"))=={tid:counts[name] for tid,(name,k) in spec.items()}
        dst.close();dst=None
        # Standard ROS bag metadata; preserve original message types/QoS, change only selection.
        new=copy.deepcopy(info);new["storage_identifier"]="sqlite3";new["relative_file_paths"]=[dbpath.name]
        new["duration"]={"nanoseconds":last_bag-first_bag};new["starting_time"]={"nanoseconds_since_epoch":first_bag};new["message_count"]=sum(counts.values())
        new["topics_with_message_count"]=[dict(v,message_count=counts[v["topic_metadata"]["name"]]) for v in info["topics_with_message_count"] if v["topic_metadata"]["name"] in wanted]
        if "files" in new:new["files"]=[{"path":dbpath.name,"starting_time":new["starting_time"],"duration":new["duration"],"message_count":new["message_count"]}]
        new["compression_format"]="";new["compression_mode"]=""
        (bagdir/"metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information":new},sort_keys=False))
        report.update({"bag_sha256":hash_stream(dbpath),"slice_gate":True})
    except Exception as ex:
        report["error"]=f"{type(ex).__name__}: {ex}";print(report["error"],flush=True)
    finally:
        if dst is not None:dst.close()
        if db is not None:db.close()
        if vfs is not None:vfs.unregister()
        if src is not None:report.update({"range_bytes":src.fetched,"range_requests":src.requests})
        if not report["slice_gate"]:
            import shutil
            shutil.rmtree(bagdir,ignore_errors=True)
        b.save(a.out/"slice-audit.json",report)
        print(json.dumps(report,indent=2,allow_nan=False),flush=True)
    return 0 if report["slice_gate"] else 2
if __name__=="__main__":raise SystemExit(main())
