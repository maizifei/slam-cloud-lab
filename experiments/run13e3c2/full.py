#!/usr/bin/env python3
"""Run13-E3-C2: one pinned full object, exhaustive receiver metadata extraction.
Only derived telemetry/evidence persists; no production calibration or HF injection.
"""
import argparse, bisect, collections, hashlib, json, math, os, shutil, sqlite3, statistics, sys, time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"run13e3c"))
import audit as c
b=c.b
from rosbags.typesys import get_types_from_msg

DOWNLOAD_SECONDS=1500
MAX_BYTES=c.OBJ["size"]
RECEIVERS=c.RECEIVERS
KINDS=c.KINDS
UTC0=315964800
LEAP=18

def utc(t):return UTC0+t/1000-LEAP

def download(path,report,out):
    if path.exists():raise RuntimeError("refusing to reuse unverified local bag")
    if shutil.disk_usage(path.parent).free<MAX_BYTES+2*1024**3:
        raise RuntimeError("insufficient disk for one exact object plus 2 GiB margin")
    report["download"]={"expected_bytes":MAX_BYTES,"expected_etag":c.OBJ["etag"],"bytes":0}
    h=hashlib.sha256();started=time.monotonic();written=0;mark=0
    for attempt in range(1,5):
        if time.monotonic()-started>DOWNLOAD_SECONDS:raise RuntimeError("download deadline")
        try:
            req={"Range":f"bytes={written}-{MAX_BYTES-1}","If-Match":c.OBJ["etag"]}
            with b.request(b.url(c.OBJ["key"]),req) as r:
                expected=f"bytes {written}-{MAX_BYTES-1}/{MAX_BYTES}"
                if r.status!=206 or r.headers.get("Content-Range")!=expected or r.headers.get("ETag")!=c.OBJ["etag"]:
                    raise ValueError("server returned mismatched immutable range/ETag")
                if int(r.headers.get("Content-Length","-1"))!=MAX_BYTES-written:
                    raise ValueError("server Content-Length mismatch")
                with path.open("ab") as f:
                    while written<MAX_BYTES:
                        if time.monotonic()-started>DOWNLOAD_SECONDS:raise RuntimeError("download deadline")
                        chunk=r.read(min(8*1024**2,MAX_BYTES-written))
                        if not chunk:raise OSError("early EOF")
                        if len(chunk)>MAX_BYTES-written:raise ValueError("oversized response")
                        f.write(chunk);h.update(chunk);written+=len(chunk)
                        if written-mark>=1024**3:
                            mark=written
                            print(f"download {written}/{MAX_BYTES} bytes",flush=True)
                            report["download"]["bytes"]=written;b.save(out/"audit-full.json",report)
            if written==MAX_BYTES:break
        except ValueError:raise
        except Exception as ex:
            print(f"download attempt {attempt} interrupted at {written}: {type(ex).__name__}: {ex}",flush=True)
            report["download"]["bytes"]=written;b.save(out/"audit-full.json",report)
            if attempt==4 or time.monotonic()-started>DOWNLOAD_SECONDS:raise
            time.sleep(3)
    if written!=MAX_BYTES or path.stat().st_size!=MAX_BYTES:raise RuntimeError("object incomplete")
    report["download"].update({"bytes":written,"sha256":h.hexdigest(),"seconds":time.monotonic()-started,"attempts":attempt})
    b.save(out/"audit-full.json",report)

def save_config(row):
    bag,head,m=row
    return {"bag_ns":bag,"header_s":head,"gps_epoch_ms":b.gps_epoch(m),"config":c.config(m)}

def exact_scan(path,ts,tdefs,report,out):
    path=path.resolve()
    conn=sqlite3.connect(path.as_uri()+"?mode=ro&immutable=1",uri=True)
    conn.execute("PRAGMA query_only=ON")
    conn.execute("PRAGMA cache_size=-65536")
    rows={r:{k:[] for k in KINDS} for r in RECEIVERS}
    gyro={r:[] for r in RECEIVERS}
    names={f"/vehicle_8/novatel_{r}/{k}":(r,k,kind) for r in RECEIVERS for k,kind in KINDS.items()}
    spec={}
    try:
        cols=list(conn.execute("PRAGMA table_info(messages)"))
        if not any(x[1]=="id" and x[2].upper()=="INTEGER" and x[5]==1 for x in cols):
            raise RuntimeError("messages.id schema mismatch")
        for tid,name,kind in conn.execute("SELECT id,name,type FROM topics"):
            if name not in names:continue
            r,k,expected=names[name]
            if kind!=expected or tdefs[name]["type"]!=expected:raise RuntimeError(f"topic type mismatch: {name}")
            if (r,k) in [(v[0],v[1]) for v in spec.values()]:raise RuntimeError(f"duplicate topic: {name}")
            spec[tid]=(r,k,kind,name)
        if len(spec)!=len(names):raise RuntimeError("missing desired receiver topics")
        placeholders=",".join("?" for _ in spec)
        sql=f"SELECT id,topic_id,timestamp,data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY id"
        report["sql_query_plan"]=list(conn.execute("EXPLAIN QUERY PLAN "+sql,tuple(spec)))
        expected={f"{v[0]}/{v[1]}":int(tdefs[v[3]]["count"]) for v in spec.values()}
        report["expected_counts"]=expected
        report["selected_metadata_counts"]=expected.copy()
        count=collections.Counter();errors=[];last_id=-1
        config_evidence={r:[] for r in RECEIVERS}
        for mid,tid,bag,data in conn.execute(sql,tuple(spec)):
            if mid<=last_id:raise RuntimeError("row order violated")
            last_id=mid;r,k,kind,name=spec[tid]
            key=r+"/"+k
            count[key]+=1
            try:
                m=ts.deserialize_cdr(data,kind)
                h=b.stamps(m,bag)
                if k=="rawimux":
                    v=m.angular_velocity
                    if h is not None and all(math.isfinite(x) for x in (v.x,v.y,v.z)):
                        gyro[r].append((h,float(v.x),float(v.y),float(v.z)))
                else:
                    row=(bag,h,m)
                    rows[r][k].append(row)
                    if k=="insconfig":
                        cfg=save_config(row)
                        config_evidence[r].append(cfg)
                        report["insconfig_evidence"]=config_evidence
                        print(json.dumps({"receiver":r,"config_record":cfg},allow_nan=False),flush=True)
                        b.save(out/"audit-full.json",report)
            except Exception as ex:
                if len(errors)<100:errors.append({"id":mid,"topic":name,"error":f"{type(ex).__name__}: {ex}"})
            if sum(count.values())%25000==0:print(f"selected records scanned={sum(count.values())}",flush=True)
        report["exact_counts"]=dict(count);report["decode_errors"]=errors
        report["count_gate"]=(dict(count)==expected and not errors)
        report["insconfig_evidence"]=config_evidence
        report["imu_valid_sample_count"]={r:len(gyro[r]) for r in RECEIVERS}
    finally:conn.close()
    return rows,gyro

def circ(vals):return c.circular(vals)
def scalar(vals):
    st=b.describe(vals)
    if vals:st["rms"]=math.sqrt(sum(x*x for x in vals)/len(vals))
    return st

def angle_residual(values,offset):
    res=[c.wrap(x-offset) for x in values]
    return {"signed_deg":scalar(res),"absolute_deg":scalar([abs(x) for x in res])}

def nearest(sorted_t,target):
    i=bisect.bisect_left(sorted_t,target)
    return min((j for j in (i-1,i) if 0<=j<len(sorted_t)),key=lambda j:abs(sorted_t[j]-target),default=None)

def valid_vel(m):return int(m.sol_status.status)==0 and int(m.vel_type.type)!=0 and all(math.isfinite(x) for x in (m.hor_speed,m.trk_gnd,m.latency)) and 0<=m.latency<=1 and 0<=m.trk_gnd<360

def course_rows(rows,gyro):
    # Motion direction is not vehicle attitude. Raw IMU time-domain matching is diagnostic.
    v=[]
    for _,_,m in rows["bestvel"]:
        t=b.gps_epoch(m)
        if t is not None and valid_vel(m):v.append((t-1000*m.latency,m))
    v.sort(key=lambda x:x[0]);vt=[x[0] for x in v]
    g=sorted(gyro,key=lambda x:x[0]);gt=[x[0] for x in g]
    ret=[]
    for _,_,m in rows["heading2"]:
        t=b.gps_epoch(m)
        if t is None or not b.heading_quality(m):continue
        k=nearest(vt,t)
        if k is None or abs(vt[k]-t)>100 or v[k][1].hor_speed<5:continue
        j=nearest(gt,utc(t));rate=None
        if j is not None and abs(gt[j]-utc(t))<=.02:rate=math.sqrt(sum(x*x for x in g[j][1:]))
        ret.append({"gps_epoch_ms":t,"heading_minus_course_deg":c.wrap(m.heading-v[k][1].trk_gnd),
            "speed_mps":float(v[k][1].hor_speed),"velocity_latency_s":float(v[k][1].latency),
            "corrected_epoch_delta_ms":vt[k]-t,"gyro_norm_radps":rate,"low_turn_proxy":rate is not None and rate<.1})
    return ret

def course_report(data,nominal,start):
    # Pre-specified coarse hypotheses from E3-C; fit train only, evaluate holdout.
    cut=start+300000
    subsets={"all":data,"train_low_turn":[x for x in data if x["gps_epoch_ms"]<cut and x["low_turn_proxy"]],
        "holdout_low_turn":[x for x in data if x["gps_epoch_ms"]>=cut and x["low_turn_proxy"]]}
    vals={k:[r["heading_minus_course_deg"] for r in v] for k,v in subsets.items()}
    fit=circ(vals["train_low_turn"])
    result={"nominal_offset_deg":nominal,"split_gps_epoch_ms":cut,
        "coarse_hypothesis":{k:angle_residual(v,nominal) for k,v in vals.items()},
        "train_offset_diagnostic":fit,"holdout_fitted_offset_diagnostic":None,
        "note":"Course-based exploratory hypothesis, never physical calibration or independent attitude truth."}
    if fit["n"]>=5:
        result["holdout_fitted_offset_diagnostic"]=angle_residual(vals["holdout_low_turn"],fit["mean_deg"])
    return result

def integrator(gyro):
    # Sort by actual reported header; omit ambiguous duplicate timestamps.
    groups=collections.defaultdict(list)
    for x in gyro:groups[x[0]].append(x)
    g=[v[0] for t,v in sorted(groups.items()) if len(v)==1]
    if len(g)<2:return lambda a,z:None
    times=[x[0] for x in g];w=[x[3] for x in g];integ=[0.];bad=[0]
    for i in range(1,len(g)):
        dt=times[i]-times[i-1]
        integ.append(integ[-1]+.5*(w[i]+w[i-1])*dt)
        bad.append(bad[-1]+int(dt>.03))
    def query(start,end):
        if start<times[0] or end>times[-1] or end<=start:return None
        i=bisect.bisect_right(times,start)-1
        j=bisect.bisect_left(times,end)
        if i<0 or j>=len(times) or bad[j]!=bad[i]:return None
        def primitive(t):
            k=bisect.bisect_right(times,t)-1
            if k==len(times)-1:return integ[k]
            dt=t-times[k];s=(w[k+1]-w[k])/(times[k+1]-times[k])
            return integ[k]+w[k]*dt+.5*s*dt*dt
        return primitive(end)-primitive(start)
    return query

def relative_report(rows,gyro):
    h=sorted(c.unique_epoch(rows["heading2"]).items())
    fn=integrator(gyro);out={}
    for shift in (-.05,0.,.05):
        res=[]
        for (t,a),(u,z) in zip(h,h[1:]):
            if u-t!=1000 or not(b.heading_quality(a[2]) and b.heading_quality(z[2])):continue
            estimate=fn(utc(t)+shift,utc(u)+shift)
            if estimate is None:continue
            delta=-c.wrap(z[2].heading-a[2].heading)
            res.append(c.wrap(delta-math.degrees(estimate)))
        out[str(shift)]=scalar(res)
    return {"ENU_heading_delta_minus_integrated_imu_z_deg":out,
            "note":"Planar small-roll/pitch proxy with reported ROS IMU clock, not calibrated timing or independent attitude truth. No shift fitted or promoted."}

def summarize(rows,gyro,report,out):
    result={};cross=c.cross_heading(rows)
    for r in RECEIVERS:
        data=rows[r]
        htimes=[b.gps_epoch(m) for _,_,m in data["heading2"] if b.gps_epoch(m) is not None]
        start=min(htimes) if htimes else 0
        proxy=course_rows(data,gyro[r])
        result[r]={"heading":b.audit_heading(data["heading2"]),
            "position":b.audit_position(data["bestgnsspos"]),
            "heading_position_pairing":b.paired(data["heading2"],data["bestgnsspos"]),
            "heading_time":c.time_summary(data["heading2"]),"position_time":c.time_summary(data["bestgnsspos"]),
            "time_log_utc_offset_s":b.describe([m.utc_offset for _,_,m in data["time"]]),
            "time_status_counts":dict(collections.Counter(str(m.utc_status) for _,_,m in data["time"])),
            "config_records":len(data["insconfig"]),
            "course_proxy":course_report(proxy,90. if r=="bottom" else 180.,start),
            "relative_imu_proxy":relative_report(data,gyro[r])}
        # Small derived records, not the full bag or raw LiDAR/IMU payloads.
        b.save(out/f"{r}-heading.json",c.heading_rows(data["heading2"]))
        b.save(out/f"{r}-course-proxy.json",proxy)
    result["cross_receiver_heading_delta"]=circ([x["top_minus_bottom_deg"] for x in cross])
    result["cross_receiver_residual_90_deg"]=angle_residual([x["top_minus_bottom_deg"] for x in cross],90.)
    result["cross_receiver_header_delta_ms"]=b.describe([x["header_top_minus_bottom_ms"] for x in cross if x["header_top_minus_bottom_ms"] is not None])
    result["cross_receiver_primary_position_separation_m"]=c.cross_position(rows)
    b.save(out/"cross-heading.json",cross)
    report["summary"]=result
    configs=report.get("insconfig_evidence",{})
    report["config_payload_gate"]=bool(report.get("count_gate") and all(len(configs.get(r,[]))==3 for r in RECEIVERS))
    report["calibration_gate"]=False
    report["independent_attitude_reference_gate"]=False
    report["next_gate"]="REVIEW_EXHAUSTIVE_CONFIG_AND_HOLDOUT" if report["config_payload_gate"] else "EXTRACTION_INCOMPLETE"

def selftest():
    assert nearest([1,2,4],3.8)==2
    f=integrator([(100+i*.01,0,0,1.) for i in range(201)])
    assert abs(f(100.1,101.1)-1)<1e-8
    f=integrator([(100.,0,0,1.),(100.1,0,0,1.)])
    assert f(100.,100.1) is None
    assert angle_residual([179,-179],180)["signed_deg"]["rms"]==1
    print("full audit helper selftest PASS")

def main():
    p=argparse.ArgumentParser();p.add_argument("--repo",type=Path,required=True);p.add_argument("--out",type=Path,required=True);p.add_argument("--bag",type=Path,required=True)
    args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    report={"run":"Run13-E3-C2","source_object":c.OBJ,"source_metadata_sha256":c.META_SHA,"schema_commit":b.PIN,
            "scope":"full-sequence receiver diagnostic, no HF injection/replay or independent ground truth",
            "calibration_gate":False,"independent_attitude_reference_gate":False}
    try:
        selftest()
        raw=b.small(b.url(c.META))
        if hashlib.sha256(raw).hexdigest()!=c.META_SHA:raise RuntimeError("metadata changed since E3-C")
        info,tdefs=b.topic_defs(raw)
        ts=b.make_store(args.repo);defs={}
        for n in c.EXTRA:
            defs.update(get_types_from_msg((args.repo/"ros2_custom_msgs/novatel_oem7_msgs/msg"/(n+".msg")).read_text(),b.NOV+n))
        ts.register(defs)
        report["urdf_candidate_geometry"]=c.read_urdf(args.repo)
        b.save(args.out/"audit-full.json",report)
        download(args.bag,report,args.out)
        rows,gyro=exact_scan(args.bag,ts,tdefs,report,args.out)
        b.save(args.out/"audit-full.json",report)
        summarize(rows,gyro,report,args.out)
    except Exception as ex:
        report["error"]=f"{type(ex).__name__}: {ex}"
        print(report["error"],flush=True)
    finally:
        b.save(args.out/"audit-full.json",report)
        if report.get("summary"):print(json.dumps(report["summary"],indent=2,allow_nan=False),flush=True)
        print(json.dumps({k:report.get(k) for k in ("download","count_gate","config_payload_gate","calibration_gate","independent_attitude_reference_gate","next_gate","error")},allow_nan=False),flush=True)
    return 0 if report.get("config_payload_gate") and not report.get("error") else 2

if __name__=="__main__":raise SystemExit(main())
