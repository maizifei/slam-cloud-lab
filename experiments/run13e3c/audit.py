#!/usr/bin/env python3
"""Run13 E3-C: audit recorded calibration, timing and cross-receiver semantics.
No HF injection, no calibration fit, no independent truth inferred from GNSS course.
"""
import argparse, collections, hashlib, json, math, statistics, sys, xml.etree.ElementTree as ET
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "run13e3b"))
import probe as b
from rosbags.typesys import get_types_from_msg

OBJ={"key":"RACECAR-ROS2/S3/M-SOLO-FAST-100-140/M-SOLO-FAST-100-140.db3",
     "size":20711575552,"etag":'"8fe1682076090cd1a36fc241069a5fb4-2470"'}
META="RACECAR-ROS2/S3/M-SOLO-FAST-100-140/metadata.yaml"
META_SHA="c079c69b2b915fed25f75cdcd27a781903c7cfabb240a94000c7af708f8ff968"
START=1641583690000429077
WINDOWS=((0,4),(4,2),(15,2),(60,3),(180,3),(450,3),(840,3),(896,2))
RECEIVERS=("bottom","top")
EXTRA=("BESTVEL","TIME","INSCONFIG","Translation","Rotation","INSAlignmentMode","INSOutputFrame",
       "INSReceiverStatus","TranslationOffset","RotationalOffset","INSFrame","INSSourceStatus")
KINDS={"heading2":b.NOV+"HEADING2","bestgnsspos":b.NOV+"BESTPOS","bestvel":b.NOV+"BESTVEL",
       "insconfig":b.NOV+"INSCONFIG","time":b.NOV+"TIME","rawimux":"sensor_msgs/msg/Imu"}
LIMITS={"heading2":16,"bestgnsspos":160,"bestvel":160,"insconfig":16,"time":16,"rawimux":550}
# Modest increase for many dispersed windows; cache remains bounded by bytes read.
b.MAX_BYTES=384*1024**2
b.MAX_REQUESTS=6144
b.MAX_SECONDS=720

def finite(x):
    return float(x) if math.isfinite(float(x)) else None

def vector(*v):return [finite(x) for x in v]
def wrap(x):return (x+180.0)%360.0-180.0
def circular(vals):
    vals=[v for v in vals if v is not None and math.isfinite(v)]
    if not vals:return {"n":0}
    c=sum(math.cos(math.radians(v)) for v in vals)/len(vals)
    s=sum(math.sin(math.radians(v)) for v in vals)/len(vals)
    m=math.degrees(math.atan2(s,c))
    return {"n":len(vals),"mean_deg":m,"resultant_length":math.hypot(c,s),
            "abs_deviation_from_mean_deg":b.describe([abs(wrap(v-m)) for v in vals])}

def config(m):
    ts=[{"type":int(x.translation.type),"frame":int(x.frame.frame),
         "xyz_m":vector(x.x_offset,x.y_offset,x.z_offset),
         "sigma_m":vector(x.x_uncertainty,x.y_uncertainty,x.z_uncertainty),
         "source_status":int(x.translation_source.status)} for x in m.translations]
    rs=[{"type":int(x.rotation.offset),"frame":int(x.frame.frame),
         "xyz_deg":vector(x.x_rotation,x.y_rotation,x.z_rotation),
         "sigma_deg":vector(x.x_rotation_stdev,x.y_rotation_stdev,x.z_rotation_stdev),
         "source_status":int(x.rotation_source.status)} for x in m.rotations]
    if len(ts)!=int(m.number_of_translations) or len(rs)!=int(m.number_of_rotations):
        raise RuntimeError("INSCONFIG array count mismatch")
    a=[x for x in ts if x["type"]==1];c=[x for x in ts if x["type"]==2]
    candidate=None
    if len(a)==len(c)==1 and a[0]["frame"]==c[0]["frame"] and None not in a[0]["xyz_m"]+c[0]["xyz_m"]:
        vec=[y-x for x,y in zip(a[0]["xyz_m"],c[0]["xyz_m"])]
        candidate={"ant1_to_ant2_configured_m":vec,"norm_m":math.sqrt(sum(x*x for x in vec)),
          "frame":a[0]["frame"],"source_status":[a[0]["source_status"],c[0]["source_status"]],
          "note":"Configured offsets only; no validation of physical measurement, frame mapping or HEADINGOFFSET."}
    return {"imu_type":int(m.imu_type),"mapping":int(m.mapping),"alignment_mode":int(m.alignment_mode.mode),
            "relative_ins_output_frame":int(m.relative_ins_output_frame.frame),
            "translation_count":len(ts),"rotation_count":len(rs),"translations":ts,"rotations":rs,
            "configured_baseline_candidate":candidate}

def unique_epoch(rows):
    groups=collections.defaultdict(list)
    for row in rows:
        t=b.gps_epoch(row[2])
        if t is not None:groups[t].append(row)
    return {t:v[0] for t,v in groups.items() if len(v)==1}

def time_summary(rows):
    # S3 was recorded in 2022; GPS-UTC offset for that epoch is 18 seconds.
    # Preserve raw TIME log evidence, do NOT calibrate any sensor clock here.
    return {"header_minus_expected_utc_ms":b.describe([(h-(315964800+t/1000-18))*1e3
              for _,h,m in rows if h is not None and (t:=b.gps_epoch(m)) is not None]),
            "bag_minus_header_ms":b.describe([(bag/1e9-h)*1e3 for bag,h,_ in rows if h is not None]),
            "time_status":dict(collections.Counter(str(m.nov_header.time_status) for _,_,m in rows))}

def heading_rows(rows):
    return [{"gps_epoch_ms":b.gps_epoch(m),"bag_ns":bag,"header_s":h,
             "heading_deg":finite(m.heading),"pitch_deg":finite(m.pitch),
             "sigma_deg":finite(m.heading_stdev),"length_raw_m":finite(m.length),
             "sol_status":int(m.sol_status.status),"pos_type":int(m.pos_type.type),
             "source_bits":int(m.sol_source.source),"source_antenna_code":(int(m.sol_source.source)&12)>>2,
             "time_status":int(m.nov_header.time_status),"strict_fixed_angle_sigma":b.heading_quality(m),
             "base_id_hex":bytes(int(x)&255 for x in m.master_stn_id).hex(),
             "rover_id_hex":bytes(int(x)&255 for x in m.rover_stn_id).hex()} for bag,h,m in rows]

def cross_heading(rows):
    a=unique_epoch(rows["bottom"]["heading2"]);c=unique_epoch(rows["top"]["heading2"])
    pairs=[]
    for t in sorted(a.keys()&c.keys()):
        m=a[t][2];n=c[t][2]
        if not(b.heading_quality(m) and b.heading_quality(n)):continue
        pairs.append({"gps_epoch_ms":t,"top_minus_bottom_deg":wrap(n.heading-m.heading),
                      "sigma_bottom_deg":finite(m.heading_stdev),"sigma_top_deg":finite(n.heading_stdev),
                      "header_top_minus_bottom_ms":(c[t][1]-a[t][1])*1000 if a[t][1] is not None and c[t][1] is not None else None})
    return pairs

def ecef(m):
    # BESTPOS hgt is MSL; plus undulation converts to ellipsoid height.
    lat,lon=math.radians(m.lat),math.radians(m.lon);h=m.hgt+m.undulation
    a=6378137.;e2=6.69437999014e-3
    n=a/math.sqrt(1-e2*math.sin(lat)**2)
    return [(n+h)*math.cos(lat)*math.cos(lon),(n+h)*math.cos(lat)*math.sin(lon),
            (n*(1-e2)+h)*math.sin(lat)]

def cross_position(rows):
    a=unique_epoch(rows["bottom"]["bestgnsspos"]);c=unique_epoch(rows["top"]["bestgnsspos"])
    d=[]
    for t in sorted(a.keys()&c.keys()):
        m,n=a[t][2],c[t][2]
        if b.fixed(m) and b.fixed(n) and all(math.isfinite(q) for q in (m.lat,m.lon,m.hgt,m.undulation,n.lat,n.lon,n.hgt,n.undulation)):
            d.append(math.dist(ecef(m),ecef(n)))
    return b.describe(d)

def course_compare(r):
    # BESTVEL is a direction-of-motion proxy, never an independent yaw reference.
    # Match the latency-corrected GPS epoch and report the turn rate separately.
    vs=[]
    for _,_,m in r["bestvel"]:
        t=b.gps_epoch(m)
        if t is not None and int(m.sol_status.status)==0 and int(m.vel_type.type)!=0 and all(math.isfinite(x) for x in (m.hor_speed,m.trk_gnd,m.latency)) and 0<=m.latency<=1 and 0<=m.trk_gnd<360:
            vs.append((t-1000*m.latency,m))
    ret=[]
    for _,h,m in r["heading2"]:
        t=b.gps_epoch(m)
        if not b.heading_quality(m) or t is None or not vs:continue
        vt,v=min(vs,key=lambda x:abs(x[0]-t))
        if abs(vt-t)>100 or v.hor_speed<5:continue
        imu=[(abs(ih-h),im) for _,ih,im in r["rawimux"] if h is not None and ih is not None]
        rate=None
        if imu:
            d,im=min(imu,key=lambda x:x[0])
            if d<=0.02:
                u=im.angular_velocity
                rate=finite(math.sqrt(u.x*u.x+u.y*u.y+u.z*u.z))
        ret.append({"gps_epoch_ms":t,"heading_minus_course_deg":wrap(m.heading-v.trk_gnd),
                    "speed_mps":finite(v.hor_speed),"velocity_latency_s":finite(v.latency),
                    "velocity_type":int(v.vel_type.type),"corrected_epoch_delta_ms":vt-t,
                    "gyro_norm_radps":rate,"low_turn_proxy":rate is not None and rate<0.1})
    return ret

def inspect_window(db,ts,topics,offset,duration):
    e={"offset_s":offset,"duration_s":duration,"receivers":{}}
    indexed,plan=b.index_ids(db,START+offset*10**9,START+(offset+duration)*10**9)
    e["indexed_count"]=len(indexed);e["query_plan"]=plan
    specs={}
    for rec in RECEIVERS:
        for topic,kind in KINDS.items():
            name=f"/vehicle_8/novatel_{rec}/{topic}"
            if name not in topics or topics[name][1]!=kind:raise RuntimeError(f"expected topic missing/type mismatch: {name}")
            specs[rec,topic]=(topics[name][0],kind)
    chosen=b.group_ids(db,indexed,{tid:LIMITS[topic] for (rec,topic),(tid,_) in specs.items()})
    rows={rec:{} for rec in RECEIVERS}
    for (rec,topic),(tid,kind) in specs.items():
        # Fail individual decoding only; preserve diagnostic evidence for other topics.
        try:rows[rec][topic]=b.select_rows(db,ts,chosen.get(tid,[]),kind)
        except Exception as ex:
            e.setdefault("decode_errors",{})[f"{rec}/{topic}"]=f"{type(ex).__name__}: {ex}"
            rows[rec][topic]=[]
    for rec,v in rows.items():
        d={"decoded_counts":{k:len(x) for k,x in v.items()},
           "heading":heading_rows(v["heading2"]),"heading_summary":b.audit_heading(v["heading2"]),
           "position_summary":b.audit_position(v["bestgnsspos"]),
           "heading_time":time_summary(v["heading2"]),"position_time":time_summary(v["bestgnsspos"]),
           "heading_position_epoch_pairs":b.paired(v["heading2"],v["bestgnsspos"]),
           "insconfig":[{"gps_epoch_ms":b.gps_epoch(m),"header_s":h,"config":config(m)} for _,h,m in v["insconfig"]],
           "time_log":[{"gps_epoch_ms":b.gps_epoch(m),"utc_offset_raw_s":finite(m.utc_offset),
               "utc_status":int(m.utc_status),"clock_status":int(m.clock_status)} for _,_,m in v["time"]],
           "course_proxy":course_compare(v)}
        e["receivers"][rec]=d
    e["cross_receiver_heading_pairs"]=cross_heading(rows)
    e["cross_receiver_primary_position_separation_m"]=cross_position(rows)
    e["window_read_complete"]=not e.get("decode_errors")
    return e

def summarize(report):
    windows=report["windows"]
    summary={}
    cross=[]
    for rec in RECEIVERS:
        d=[w["receivers"][rec] for w in windows if rec in w.get("receivers",{})]
        h=[x for r in d for x in r["heading"]]
        cfg=[x for r in d for x in r["insconfig"]]
        proxy=[x for r in d for x in r["course_proxy"]]
        summary[rec]={"decoded_heading":len(h),"valid_fixed_heading":sum(x["strict_fixed_angle_sigma"] for x in h),
            "source_antenna_codes":dict(collections.Counter(str(x["source_antenna_code"]) for x in h)),
            "insconfig_decoded":len(cfg),"configured_baseline_candidates":[x for x in cfg if x["config"]["configured_baseline_candidate"]],
            "course_proxy_difference":circular([x["heading_minus_course_deg"] for x in proxy]),
            "low_turn_course_proxy_difference":circular([x["heading_minus_course_deg"] for x in proxy if x["low_turn_proxy"]])}
    for w in windows:cross.extend(w.get("cross_receiver_heading_pairs",[]))
    summary["cross_receiver_heading_delta"]=circular([x["top_minus_bottom_deg"] for x in cross])
    report["summary"]=summary
    report["audit_gate"]=bool(all(summary[r]["valid_fixed_heading"] for r in RECEIVERS) and len(cross)>=4 and sum(w.get("window_read_complete",False) for w in windows)>=2)
    # A complete audit can show that calibration is missing. These separate gates
    # cannot be passed just because a course proxy or two receivers agree.
    report["calibration_gate"]=False
    report["independent_attitude_reference_gate"]=False
    report["next_gate"]="REVIEW_CONFIG_GEOMETRY_AND_REFERENCE" if report["audit_gate"] else "AUDIT_INCOMPLETE"

def read_urdf(repo):
    result={}
    for path in sorted((repo/"racecar_utils/urdf").glob("*.urdf")):
        root=ET.parse(path).getroot()
        result[path.name]=[{"joint":k.get("name"),"parent":k.find("parent").get("link"),
            "child":k.find("child").get("link"),"origin":dict(k.find("origin").attrib) if k.find("origin") is not None else {}}
            for k in root.findall("joint") if any(s in (k.get("name") or "").lower() for s in ("gps","imu","luminar"))]
    return result

def selftest():
    assert wrap(359-1)==-2 and wrap(1-359)==2
    assert abs(abs(circular([179,-179])["mean_deg"])-180)<1e-6
    assert circular([])=={"n":0}
    b.selftest()
    print("Run13 E3-C timing/circular-statistics selftest PASS")

def main():
    p=argparse.ArgumentParser();p.add_argument("--repo",type=Path,required=True);p.add_argument("--out",type=Path,required=True)
    args=p.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    selftest()
    ts=b.make_store(args.repo)
    defs={}
    for n in EXTRA:
        path=args.repo/"ros2_custom_msgs/novatel_oem7_msgs/msg"/(n+".msg")
        defs.update(get_types_from_msg(path.read_text(),b.NOV+n))
    ts.register(defs)
    report={"dataset":"RACECAR S3","source_object":OBJ,"upstream_commit":b.PIN,
        "source_metadata_sha256":META_SHA,"scope":"bounded multi-window audit, not full sequence replay",
        "windows_requested":WINDOWS,"windows":[],"calibration_gate":False,"independent_attitude_reference_gate":False,
        "reference_note":"BESTVEL and redundant HEADING2 are correlated GNSS diagnostics, not independent attitude ground truth.",
        "header_time_note":"2022 GPS to UTC subtraction 18 s; inspect TIME log offsets; no hard sync claimed.",
        "budget":{"bytes":b.MAX_BYTES,"requests":b.MAX_REQUESTS,"seconds":b.MAX_SECONDS}}
    db=vfs=source=None
    try:
        raw=b.small(b.url(META))
        if hashlib.sha256(raw).hexdigest()!=META_SHA:raise RuntimeError("metadata changed since B-R")
        info,tdefs=b.topic_defs(raw)
        if int(info["starting_time"]["nanoseconds_since_epoch"])!=START:raise RuntimeError("start changed")
        report["metadata_counts"]={k:v for k,v in tdefs.items() if any("/novatel_"+r+"/" in k for r in RECEIVERS) or "odom" in k}
        report["urdf_candidate_geometry"]=read_urdf(args.repo)
        source=b.RangeSource(OBJ);source.prefetch_prefix()
        db,vfs=b.connection(source,"s3_e3c_read")
        topics={name:(tid,kind) for tid,name,kind in db.execute("SELECT id,name,type FROM topics")}
        for offset,duration in WINDOWS:
            try: e=inspect_window(db,ts,topics,offset,duration)
            except Exception as ex:e={"offset_s":offset,"duration_s":duration,"error":f"{type(ex).__name__}: {ex}","window_read_complete":False}
            e["cumulative_range_bytes"]=source.fetched;e["cumulative_range_requests"]=source.requests
            report["windows"].append(e);summarize(report);b.save(args.out/"audit.json",report)
            print(json.dumps(e,allow_nan=False),flush=True)
            if "range read budget exhausted" in json.dumps(e):break
    except Exception as ex:report["error"]=f"{type(ex).__name__}: {ex}"
    finally:
        if db is not None:db.close()
        if vfs is not None:vfs.unregister()
        if source is not None:report["range_bytes"]=source.fetched;report["range_requests"]=source.requests
    summarize(report);b.save(args.out/"audit.json",report)
    print(json.dumps({k:v for k,v in report.items() if k not in ("windows","metadata_counts","urdf_candidate_geometry")},indent=2,allow_nan=False),flush=True)
    return 0 if report["audit_gate"] and not report.get("error") else 2

if __name__=="__main__":raise SystemExit(main())
