#!/usr/bin/env python3
"""Read-only public-source qualification. No yaw values invented or fed to HF."""
import argparse, bisect, collections, hashlib, json, math, re, sqlite3, statistics, tempfile, time
from pathlib import Path
from urllib.parse import urlencode, quote
from urllib.request import Request, urlopen
import xml.etree.ElementTree as ET
import apsw
import yaml
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

HOST = "https://racecar-dataset.s3.us-west-2.amazonaws.com"
PREFIX = "RACECAR-ROS2/"
BLOCK = 256 * 1024
MAX_BYTES = 192 * 1024**2
MAX_REQUESTS = MAX_BYTES // BLOCK
MAX_SECONDS = 420
NOV = "novatel_oem7_msgs/msg/"
PIN = "2ad1d70aad72de095ec529633f64dfc7b4ffa5f7"
MSGNAMES = ("Oem7Header", "SolutionStatus", "PositionOrVelocityType", "SolutionSource",
            "BestExtendedSolutionStatus", "HEADING2", "BESTPOS")
FIXED = 50  # NARROW_INT only; no fused INS_RTKFIXED
NS = {"s": "http://s3.amazonaws.com/doc/2006-03-01/"}

def save(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False, sort_keys=True) + "\n")

def request(url, headers=None):
    return urlopen(Request(url, headers={"User-Agent":"slam-cloud-lab-research-source-probe", **(headers or {})}), timeout=25)

def small(url, maximum=2*1024**2):
    with request(url) as r:
        data = r.read(maximum+1)
        if len(data)>maximum: raise ValueError("metadata exceeds size limit")
        return data

def url(key): return HOST + "/" + quote(key, safe="/")

def list_objects():
    objects=[]; token=None
    for _ in range(5):
        q={"list-type":"2", "prefix":PREFIX, "max-keys":"1000"}
        if token: q["continuation-token"]=token
        root=ET.fromstring(small(HOST+"/?"+urlencode(q)))
        for e in root.findall("s:Contents", NS):
            key=e.findtext("s:Key", namespaces=NS)
            objects.append({"key":key,"size":int(e.findtext("s:Size",namespaces=NS)),
                            "etag":e.findtext("s:ETag",namespaces=NS)})
        token=root.findtext("s:NextContinuationToken",namespaces=NS)
        if not token:return objects
    raise RuntimeError("object listing exceeds bounded five pages")

def topic_defs(raw):
    info=yaml.safe_load(raw)["rosbag2_bagfile_information"]
    topics={i["topic_metadata"]["name"]:{"type":i["topic_metadata"]["type"],
              "count":int(i["message_count"])} for i in info["topics_with_message_count"]}
    return info, topics

def candidates(topics):
    results=[]
    for name, t in sorted(topics.items()):
        if not name.endswith("/heading2") or t["type"]!=NOV+"HEADING2" or not t["count"]: continue
        receiver=name.rsplit("/",1)[0]
        ns=receiver.rsplit("/",1)[0]
        pos=receiver+"/bestgnsspos"
        imu=receiver+"/rawimux"
        lidar=[k for k,v in topics.items() if k.rsplit("/",1)[0]==ns
               and "luminar" in k.lower() and v["type"]=="sensor_msgs/msg/PointCloud2" and v["count"]]
        p=topics.get(pos,{}); i=topics.get(imu,{})
        results.append({"heading":name,"pos":pos if p.get("type")==NOV+"BESTPOS" and p.get("count") else None,
                        "imu":imu if i.get("type")=="sensor_msgs/msg/Imu" and i.get("count") else None,
                        "lidar":sorted(lidar,key=lambda k:("front" not in k,k)),
                        "heading_count":t["count"]})
    return results

class RangeSource:
    """Immutable S3 object, strict HTTP range, bounded RAM and network budget."""
    def __init__(self,obj):
        self.obj=obj; self.size=obj["size"];self.cache=collections.OrderedDict()
        self.fetched=self.requests=0;self.started=time.monotonic()
    def block(self,start):
        if start in self.cache:
            self.cache.move_to_end(start);return self.cache[start]
        end=min(start+BLOCK,self.size)-1
        if (self.fetched+end-start+1>MAX_BYTES or self.requests>=MAX_REQUESTS
                or time.monotonic()-self.started>MAX_SECONDS):
            raise RuntimeError("range read budget exhausted")
        self.requests+=1
        with request(url(self.obj["key"]),{"Range":f"bytes={start}-{end}","If-Match":self.obj["etag"]}) as r:
            if r.status!=206 or r.headers.get("Content-Range")!=f"bytes {start}-{end}/{self.size}":
                raise RuntimeError("server did not return exact requested range")
            if r.headers.get("ETag")!=self.obj["etag"]:raise RuntimeError("object changed")
            data=r.read(end-start+2)
        if len(data)!=end-start+1:raise RuntimeError("short range response")
        self.fetched+=len(data);self.cache[start]=data
        # 32 MiB cache, no downloaded data persisted.
        if len(self.cache)>128:self.cache.popitem(last=False)
        return data
    def read(self,amount,offset):
        end=min(offset+amount,self.size); out=[]
        while offset<end:
            start=(offset//BLOCK)*BLOCK; b=self.block(start)
            count=min(end-offset,len(b)-(offset-start))
            if count<=0:raise RuntimeError("range read made no progress")
            out.append(b[offset-start:offset-start+count]);offset+=count
        return b"".join(out)

class ReadOnlyFile:
    def __init__(self,source):self.source=source
    def xRead(self,amount,offset):return self.source.read(amount,offset)
    def xFileSize(self):return self.source.size
    def xClose(self):pass
    def xLock(self,level):pass
    def xUnlock(self,level):pass
    def xCheckReservedLock(self):return False
    def xFileControl(self,op,ptr):return False
    def xSectorSize(self):return 4096
    def xDeviceCharacteristics(self):return apsw.SQLITE_IOCAP_IMMUTABLE

class ReadOnlyVFS(apsw.VFS):
    def __init__(self,source,name):
        self.source=source; self.name=name
        super().__init__(name,"")
    def xOpen(self,name,flags):
        if not flags[0]&apsw.SQLITE_OPEN_MAIN_DB:raise apsw.CantOpenError("only main database permitted")
        flags[1]=apsw.SQLITE_OPEN_READONLY
        return ReadOnlyFile(self.source)
    def xAccess(self,name,flags):return False
    def xFullPathname(self,name):return name

def connection(source, name):
    vfs=ReadOnlyVFS(source,name)
    db=apsw.Connection("remote.db3",flags=apsw.SQLITE_OPEN_READONLY,vfs=name)
    db.execute("PRAGMA query_only=ON")
    return db,vfs

def make_store(repo):
    ts=get_typestore(Stores.ROS2_HUMBLE);defs={}
    for n in MSGNAMES:
        p=repo/"ros2_custom_msgs/novatel_oem7_msgs/msg"/(n+".msg")
        defs.update(get_types_from_msg(p.read_text(),NOV+n))
    ts.register(defs)
    return ts

def stamps(m, bag):
    h=m.header.stamp
    t=h.sec+h.nanosec*1e-9
    return t if t>0 and math.isfinite(t) else None

def gps_epoch(m):
    h=m.nov_header
    w=int(h.gps_week_number); ms=int(h.gps_week_milliseconds)
    return w*604800000+ms if w>0 and 0<=ms<604800000 else None

def describe(vals):
    v=sorted(float(x) for x in vals if x is not None and math.isfinite(x))
    if not v:return {"n":0}
    return {"n":len(v),"min":v[0],"median":statistics.median(v),"max":v[-1],
            "p95":v[math.ceil(.95*len(v))-1]}

def fixed(m):return int(m.sol_status.status)==0 and int(m.pos_type.type)==FIXED
def heading_quality(m):
    return fixed(m) and all(math.isfinite(x) for x in (m.heading,m.heading_stdev,m.length)) and 0<=m.heading<360 and 0<m.heading_stdev<=5
def audit_heading(rows):
    valid=[r for r in rows if heading_quality(r[2])]
    epochs=[gps_epoch(m) for _,_,m in rows]; epochs=[x for x in epochs if x is not None]
    return {"decoded":len(rows),"solution_status":dict(collections.Counter(str(m.sol_status.status) for _,_,m in rows)),
        "position_type":dict(collections.Counter(str(m.pos_type.type) for _,_,m in rows)),
        "source_bits":dict(collections.Counter(str(m.sol_source.source) for _,_,m in rows)),
        "time_status":dict(collections.Counter(str(m.nov_header.time_status) for _,_,m in rows)),
        "station_pairs":dict(collections.Counter(f"{bytes(int(x)&255 for x in m.master_stn_id).hex()}/{bytes(int(x)&255 for x in m.rover_stn_id).hex()}" for _,_,m in rows)),
        "valid_fixed_angle_sigma":len(valid),"length_m_raw":describe([m.length for _,_,m in rows]),
        "positive_length_count":sum(m.length>0 for _,_,m in rows),
        "minus_one_length_count":sum(m.length==-1 for _,_,m in rows),
        "heading_sigma_deg_fixed":describe([m.heading_stdev for _,_,m in valid]),
        "raw_gps_epoch_count":len(epochs),"duplicate_gps_epochs":len(epochs)-len(set(epochs)),
        "gps_nonmonotonic":sum(b<a for a,b in zip(epochs,epochs[1:])),
        "gps_positive_dt_ms":describe([b-a for a,b in zip(epochs,epochs[1:]) if b>a]),
        "header_bag_delta_ms":describe([(bag*1e-9-t)*1000 for bag,t,_ in rows if t is not None])}

def audit_position(rows):
    return {"decoded":len(rows),"fixed_position_count":sum(fixed(m) for _,_,m in rows),
        "solution_status":dict(collections.Counter(str(m.sol_status.status) for _,_,m in rows)),
        "position_type":dict(collections.Counter(str(m.pos_type.type) for _,_,m in rows)),
        "raw_gps_epoch_count":sum(gps_epoch(m) is not None for _,_,m in rows),
        "header_bag_delta_ms":describe([(bag*1e-9-t)*1000 for bag,t,_ in rows if t is not None])}

def paired(heading, position):
    p=sorted((gps_epoch(m),fixed(m)) for _,_,m in position if gps_epoch(m) is not None)
    pt=[x[0] for x in p]; counts=collections.Counter(); dt=[]
    for _,_,m in heading:
        if not heading_quality(m):continue
        t=gps_epoch(m)
        if t is None or not pt:counts["no_gps_epoch_match"]+=1;continue
        k=bisect.bisect_left(pt,t)
        j=min((x for x in (k-1,k) if 0<=x<len(pt)),key=lambda x:abs(pt[x]-t))
        if abs(pt[j]-t)>100:counts["no_gps_epoch_match"]+=1;continue
        counts["position_fixed" if p[j][1] else "position_not_fixed"]+=1;dt.append(pt[j]-t)
    return {"valid_heading_nearest_position_within_100ms":dict(counts),"signed_gps_dt_ms":describe(dt),
            "note":"Raw GNSS GPS-week milliseconds matching only; not an independence proof or truth."}

def select_rows(db,ts,topic_id,kind,start,end,limit):
    rows=[]
    for bag, data in db.execute("SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<? ORDER BY timestamp LIMIT ?",(topic_id,start,end,limit)):
        m=ts.deserialize_cdr(data,kind)
        rows.append((bag,stamps(m,bag),m))
    return rows

def sensor_summary(db,ts,tid,kind,start,end,limit):
    rows=select_rows(db,ts,tid,kind,start,end,limit)
    ret={"decoded_sample":len(rows),"header_bag_delta_ms":describe([(bag*1e-9-t)*1000 for bag,t,_ in rows if t is not None])}
    if rows:
        m=rows[0][2];ret["frame_id"]=m.header.frame_id
        if kind.endswith("PointCloud2"):ret["fields"]=[{"name":f.name,"offset":f.offset,"datatype":f.datatype,"count":f.count} for f in m.fields]
    return ret

def sample(obj, streams, ts, tag, start_ns):
    source=RangeSource(obj); evidence={"object":obj,"streams":streams,"window_s":30,"sample_scope":"first 30 s in one db3; no replay or truth"}
    db=None; vfs=None
    try:
        db,vfs=connection(source,"s3_read_"+str(tag))
        topics={name:(tid,kind) for tid,name,kind in db.execute("SELECT id,name,type FROM topics")}
        evidence["db_topic_count"]=len(topics)
        ids={k:topics[streams[k]][0] for k in ("heading","pos","imu") if streams.get(k) in topics}
        end=start_ns+30*10**9
        # Query range with timestamp index, never scan/download the whole database deliberately.
        plan=list(db.execute("EXPLAIN QUERY PLAN SELECT timestamp,data FROM messages WHERE topic_id=? AND timestamp>=? AND timestamp<? ORDER BY timestamp LIMIT ?",(ids["heading"],start_ns,end,1000)))
        evidence["query_plan"]=plan
        if not any("SEARCH" in str(r).upper() and "INDEX" in str(r).upper() for r in plan):
            raise RuntimeError("no bounded indexed timestamp query")
        h=select_rows(db,ts,ids["heading"],NOV+"HEADING2",start_ns,end,1000)
        evidence["heading"]=audit_heading(h)
        evidence["heading_payload_gate"]=bool(evidence["heading"]["valid_fixed_angle_sigma"])
        p=select_rows(db,ts,ids["pos"],NOV+"BESTPOS",start_ns,end,1500) if "pos" in ids else []
        evidence["position"]=audit_position(p);evidence["paired"]=paired(h,p)
        if "imu" in ids:
            evidence["imu"]=sensor_summary(db,ts,ids["imu"],"sensor_msgs/msg/Imu",start_ns,end,100)
        if streams["lidar"]:
            lid=streams["lidar"][0];evidence["lidar_topic"]=lid
            evidence["lidar"]=sensor_summary(db,ts,topics[lid][0],"sensor_msgs/msg/PointCloud2",start_ns,end,2)
        evidence["payload_gate"]=bool(evidence["heading_payload_gate"] and len(p) and evidence.get("imu",{}).get("decoded_sample") and evidence.get("lidar",{}).get("decoded_sample"))
    except Exception as e:
        evidence["error"]=f"{type(e).__name__}: {e}"
        evidence["payload_gate"]=False
    finally:
        if db is not None:db.close()
        if vfs is not None:vfs.unregister()
        evidence["range_bytes"]=source.fetched;evidence["range_requests"]=source.requests
    return evidence

def selftest():
    class Local:
        def __init__(self,b):self.b=b;self.size=len(b)
        def read(self,a,o):return self.b[o:o+a]
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)/"t.db"
        with sqlite3.connect(path) as c:
            c.execute("create table t(x integer)");c.execute("insert into t values(13)")
        db,vfs=connection(Local(path.read_bytes()),"test_readonly")
        assert list(db.execute("select x from t"))==[(13,)]
        try:db.execute("insert into t values(9)")
        except apsw.ReadOnlyError:pass
        else:raise AssertionError("read-only gate")
        db.close();vfs.unregister()
    assert candidates({"/v/novatel_top/heading2":{"type":NOV+"HEADING2","count":1}})[0]["pos"] is None
    assert describe([1,2,3])["median"]==2
    print("Read-only VFS and source-selection selftest PASS")

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--repo",type=Path,required=True);parser.add_argument("--out",type=Path,required=True)
    args=parser.parse_args();out=args.out;out.mkdir(parents=True,exist_ok=True)
    selftest();ts=make_store(args.repo)
    report={"dataset":"RACECAR","upstream_commit":PIN,"license":"CC BY-NC 4.0, research source qualification only",
            "all_data_replay":False,"calibration_gate":False,
            "calibration_blocker":"Verify ordered physical antennas, length semantics/HEADINGOFFSET, IMU lever arm, alignment and reference provenance separately before E3-C.",
            "inventory":[],"samples":[]}
    try:
        objects=list_objects();save(out/"s3-object-list.json",objects)
        meta=[x for x in objects if x["key"].endswith("/metadata.yaml")]
        by_parent=collections.defaultdict(list)
        for x in objects:
            if x["key"].endswith(".db3"):by_parent[x["key"].rsplit("/",1)[0]].append(x)
        ranked=[]
        for m in meta[:100]:
            rec={"metadata":m}
            try:
                raw=small(url(m["key"]));info,topics=topic_defs(raw)
                rec["metadata_sha256"]=hashlib.sha256(raw).hexdigest();rec["topics"]=topics
                rec["start_ns"]=int(info["starting_time"]["nanoseconds_since_epoch"])
                rec["duration_ns"]=int(info["duration"]["nanoseconds"])
                rec["streams"]=candidates(topics)
                files=by_parent[m["key"].rsplit("/",1)[0]]
                rec["db3_objects"]=files
                # Only choose first named file in YAML; timestamp window must be its start.
                first=info["relative_file_paths"][0]
                obj=next((x for x in files if x["key"].rsplit("/",1)[-1]==first),None)
                for s in rec["streams"]:
                    if obj:
                        full=bool(s["pos"] and s["imu"] and s["lidar"])
                        ranked.append((not full,obj["size"],obj,s,rec["start_ns"]))
            except Exception as e:rec["error"]=f"{type(e).__name__}: {e}"
            report["inventory"].append(rec)
        report["metadata_heading_candidate_count"]=len(ranked)
        report["metadata_full_candidate_count"]=sum(not x[0] for x in ranked)
        save(out/"qualification.json",report)
        # Sample at most two distinct bags, smallest eligible first.
        seen=set()
        for _,_,obj,streams,start in sorted(ranked,key=lambda x:(x[0],x[1],x[2]["key"],x[3]["heading"])):
            if obj["key"] in seen:continue
            seen.add(obj["key"])
            report["samples"].append(sample(obj,streams,ts,len(seen),start));save(out/"qualification.json",report)
            if len(seen)>=2 or report["samples"][-1]["payload_gate"]:break
        report["payload_gate"]=any(s["payload_gate"] for s in report["samples"])
        report["next_gate"]="CALIBRATION_AND_REFERENCE_REQUIRED" if report["payload_gate"] else "SOURCE_OR_PAYLOAD_BLOCKED"
    except Exception as e:
        report["error"]=f"{type(e).__name__}: {e}";report["payload_gate"]=False;report["next_gate"]="SOURCE_OR_PAYLOAD_BLOCKED"
    save(out/"qualification.json",report)
    print(json.dumps({k:v for k,v in report.items() if k!="inventory"},indent=2,allow_nan=False))
    # A metadata/availability investigation is useful even for a blocked source.
    # Explicitly fail the payload gate; calibration is always pending in this tranche.
    return 0 if report["payload_gate"] else 2

if __name__=="__main__":raise SystemExit(main())
