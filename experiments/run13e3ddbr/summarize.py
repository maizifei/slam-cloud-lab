#!/usr/bin/env python3
"""Native frontend transport/trajectory smoke audit; no independent truth."""
import bisect,csv,hashlib,json,math,statistics,sys
from pathlib import Path
out,da=map(Path,sys.argv[1:])
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def describe(v):
    if not v:return {"n":0}
    v=sorted(v);return {"n":len(v),"min":v[0],"median":statistics.median(v),"p95":v[math.ceil(.95*len(v))-1],"max":v[-1]}
def wrap(x):return math.remainder(x,2*math.pi)
a=json.loads((out/"adapter-contract.json").read_text())
expected_imu=[int(r["stamp_ns"]) for r in read(out/"imu-timing.csv")]
assert len(expected_imu)==8000 and all(y>x for x,y in zip(expected_imu,expected_imu[1:]))
expected_imu_set=set(expected_imu)
ref=json.loads((da/"extract.json").read_text())
assert ref["extract_gate"] and hashlib.sha256((da/"events.csv").read_bytes()).hexdigest()==ref["csv_sha256"]["events.csv"]
anchor=315964800+ref["anchor_gps_epoch_ms"]/1000-18
focus_start=1641583690000429077+84*10**9;focus_end=focus_start+48*10**9
timings=[r for r in read(out/"scan-timing.csv") if r["retained"]=="1"]
ends=sorted(int(r["native_valid_end_ns"]) for r in timings)
focus=[r for r in timings if focus_start<=int(r["bag_ns"])<focus_end]
hold=[r for r in read(da/"events.csv") if r["holdout"]=="1"]
if "time_s" not in hold[0]:raise ValueError("D-A event schema")
report={"scope":"D-D-B-R reliable transport repair; actual native Super-LIO output, frame-end hypothesis, two nominal extrinsic candidates, dynamic startup, no independent truth or fusion promotion","cases":{},"successful_frontend_cases":0}
def nearest(t):
    k=bisect.bisect_left(ends,t)
    return min((abs(ends[j]-t),ends[j]) for j in (k-1,k) if 0<=j<len(ends))
def rpy(r):
    x,y,z,w=(float(r[k]) for k in ("qx","qy","qz","qw"))
    n=math.sqrt(x*x+y*y+z*z+w*w);assert .99<n<1.01, f"bad quaternion norm: {n}"
    x,y,z,w=(v/n for v in (x,y,z,w))
    return (math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),math.asin(max(-1,min(1,2*(w*y-z*x)))),math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
exit_codes=dict(line.strip().split(",") for line in (out/"replay-exit.csv").read_text().splitlines())
for name in ("urdf_identity","raw_axes_rz90"):
    d=out/name;rep={"replay_exit":int(exit_codes[name]),"transport_gate":False,"trajectory_gate":False}
    report["cases"][name]=rep
    try:
        startup=json.loads((d/"startup-gate.json").read_text()) if (d/"startup-gate.json").is_file() else {}
        log=(d/"lio.log").read_text(errors="replace")
        play=(d/"play.log").read_text(errors="replace") if (d/"play.log").is_file() else ""
        imu_file=d/"lio_imu_received_ns.txt"
        rx=[int(x) for x in imu_file.read_text().splitlines() if x.strip()] if imu_file.is_file() else []
        matched=set(rx)&expected_imu_set
        unexpected=set(rx)-expected_imu_set
        imu_coverage=len(matched)/len(expected_imu)
        rx_monotonic=all(y>x for x,y in zip(rx,rx[1:]))
        init="KF init done" in log and "Map init done" in log
        rep.update({"startup_ready":startup.get("ready",False),"startup_resumed":startup.get("resumed",False),
                    "native_imu_receipts":len(rx),"native_imu_exact_matches":len(matched),"native_imu_coverage":imu_coverage,
                    "native_imu_unexpected":len(unexpected),"native_imu_monotonic":rx_monotonic,
                    "native_imu_missing":len(expected_imu_set-matched),
                    "qos_incompatible_warning": "incompatible QoS" in log or "incompatible QoS" in play,
                    "initialization_logged":init})
        rep["transport_gate"]=(rep["replay_exit"]==0 and rep["startup_ready"] and rep["startup_resumed"]
                    and not rep["qos_incompatible_warning"] and imu_coverage>=.995 and rx_monotonic and not unexpected)
        rows=read(d/"lio-odom.csv") if (d/"lio-odom.csv").is_file() else []
        t=[int(x["stamp_ns"]) for x in rows]
        rep["output_count"]=len(rows)
        if len(rows)<=50:raise ValueError("insufficient native odometry: "+str(len(rows)))
        if not all(y>x for x,y in zip(t,t[1:])):raise ValueError("nonmonotonic or duplicate output timestamps")
        rep.update(first_output_ns=t[0],last_output_ns=t[-1])
        xyz=[tuple(float(x[k]) for k in ("px","py","pz")) for x in rows]
        if not all(math.isfinite(v) for p in xyz for v in p):raise ValueError("nonfinite position")
        angles=[rpy(x) for x in rows]
        matches=[nearest(x) for x in t];errors=[x[0]/1e6 for x in matches]
        matched_ids={x[1] for x in matches if x[0]<=5_000_000}
        focus_ends={int(x["native_valid_end_ns"]) for x in focus}
        cover=len(matched_ids&focus_ends)/len(focus_ends)
        log=(d/"lio.log").read_text(errors="replace")
        init="KF init done" in log and "Map init done" in log
        rep.update({"output_count":len(rows),"focus_expected_scans":len(focus_ends),"focus_scans_matched":len(matched_ids&focus_ends),"focus_scan_coverage":cover,
            "frame_end_association_ms":describe(errors),"max_output_gap_s":max((y-x)/1e9 for x,y in zip(t,t[1:])),
            "initialization_logged":init,"output_frames":sorted({x["frame"] for x in rows}),
            "path_length_m":sum(math.dist(x,y) for x,y in zip(xyz,xyz[1:])),"max_displacement_m":max(math.dist(xyz[0],x) for x in xyz),
            "max_abs_roll_deg":max(abs(math.degrees(x[0])) for x in angles),"max_abs_pitch_deg":max(abs(math.degrees(x[1])) for x in angles),
            "adjacent_speed_m_s":describe([math.dist(x,y)/((v-u)/1e9) for x,y,u,v in zip(xyz,xyz[1:],t,t[1:])])})
        rep["frame_timing_gate"]=max(errors)<=5.
        rep["trajectory_gate"]=bool(rep["transport_gate"] and init and rep["frame_timing_gate"] and cover>=.80 and len(matched_ids)==len(t) and rep["path_length_m"]>5.)
        # Evaluate relative yaw only against withheld Top proxy, with a fixed anchor, no fitted time/yaw shift.
        def interp(ns):
            k=bisect.bisect_left(t,ns)
            if k<len(t) and t[k]==ns:return angles[k][2]
            if not 0<k<len(t) or t[k]-t[k-1]>500_000_000:return None
            return wrap(angles[k-1][2]+wrap(angles[k][2]-angles[k-1][2])*(ns-t[k-1])/(t[k]-t[k-1]))
        head0=interp(round(anchor*1e9))
        errs=[]
        if head0 is not None:
            for q in hold:
                when=anchor+float(q["time_s"])-1.
                value=interp(round(when*1e9))
                if value is not None:errs.append({"time_s":float(q["time_s"]),"relative_heading_error_deg":math.degrees(wrap(value-head0-float(q["top_yaw_rad"])))})
        rep["top_holdout_proxy"]=errs
        rep["top_holdout_proxy_rms_deg"]=math.sqrt(statistics.mean(x["relative_heading_error_deg"]**2 for x in errs)) if errs else None
        rep["filter_state_present"]=False
        if (d/"lio-filter-state.csv").is_file():
            s=read(d/"lio-filter-state.csv")
            if s:
                b=[math.sqrt(sum(float(x[k])**2 for k in ("bgx","bgy","bgz"))) for x in s]
                rep["gyro_bias_norm_deg_s"]=describe([math.degrees(x) for x in b])
                rep["filter_rows"]=len(s)
                rep["filter_state_present"]=True
                rep["first_gyro_bias_deg_s"]=[math.degrees(float(s[0][k])) for k in ("bgx","bgy","bgz")]
        if rep["trajectory_gate"] and rep["filter_state_present"]:report["successful_frontend_cases"]+=1
    except Exception as e:rep["audit_error"]=f"{type(e).__name__}: {e}"
report["frontend_smoke_gate"]=report["successful_frontend_cases"]>0
report["physical_calibration_gate"]=False;report["independent_truth_gate"]=False;report["production_promotion_gate"]=False
(out/"ddb-result.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
print(json.dumps(report,indent=2,allow_nan=False))
if not report["frontend_smoke_gate"]:raise SystemExit(2)
