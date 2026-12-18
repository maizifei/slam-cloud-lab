#!/usr/bin/env python3
"""Run13-E3-D-A: pinned real 48 s receiver replay in a relative yaw gauge.
No physical calibration, position or LIO claims. No raw course as a factor.
"""
import argparse, bisect, csv, hashlib, json, math, sys, collections
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"run13e3c2"))
import full as f
c=f.c;b=f.b
START_OFFSET=84
END_OFFSET=132
CHUNK_S=3
SIGMA_FLOOR_DEG=2.
GATE_DEG=10.
NOMINAL_BOTTOM_TO_TOP_DEG=90.
b.MAX_BYTES=384*1024**2
b.MAX_REQUESTS=6144
b.MAX_SECONDS=900

def write_csv(path,fields,rows):
    with path.open("w",newline="") as out:
        w=csv.writer(out);w.writerow(fields);w.writerows(rows)

def gate(obs_yaw,t,last_yaw,last_t,integrate):
    g=integrate(last_t,t)
    if g is None:return False,None
    innov=c.wrap(obs_yaw-last_yaw-math.degrees(g))
    return abs(innov)<=GATE_DEG,innov

def gyro_integrator(imu):
    # Diagnostic gate accepts a measured interval only if its largest intersample
    # gap is at most 100 ms; the stricter C2 30 ms proxy remains unchanged.
    samples=sorted(imu,key=lambda v:v[0])
    times=[x[0] for x in samples];w=[x[7] for x in samples]
    if any(y<=x for x,y in zip(times,times[1:])):raise RuntimeError("duplicate IMU times")
    integral=[0.];bad=[0]
    for i in range(1,len(times)):
        dt=times[i]-times[i-1]
        integral.append(integral[-1]+.5*(w[i]+w[i-1])*dt)
        bad.append(bad[-1]+int(dt>.1))
    def query(a,z):
        if a<times[0] or z>times[-1] or z<=a:return None
        i=bisect.bisect_right(times,a)-1;j=bisect.bisect_left(times,z)
        if i<0 or j>=len(times) or bad[i]!=bad[j]:return None
        def point(t):
            k=bisect.bisect_right(times,t)-1
            if k==len(times)-1:return integral[k]
            dt=t-times[k];s=(w[k+1]-w[k])/(times[k+1]-times[k])
            return integral[k]+w[k]*dt+.5*s*dt*dt
        return point(z)-point(a)
    return query

def build(rows,imu,output,report):
    top=c.unique_epoch(rows["top"]);bottom=c.unique_epoch(rows["bottom"])
    epochs=sorted(top.keys()&bottom.keys())
    if len(epochs)<40:raise RuntimeError("insufficient paired actual heading epochs")
    start=epochs[1];base=f.utc(start);anchor=top[start][2].heading
    if not b.heading_quality(top[start][2]):raise RuntimeError("invalid anchor")
    # No physical yaw assumed. Top first baseline direction defines relative gauge.
    # Bottom +90 is the pre-specified nominal relative mapping from E3-C; no fit here.
    integrate=gyro_integrator(imu)
    last={r:(0.,base) for r in ("top","bottom")}
    events=[];diag=[]
    for i,t in enumerate(epochs):
        if t<=start or t>=epochs[-1]:continue
        event=t-start
        if event%1000:raise RuntimeError("non-integral epoch spacing")
        holdout=(event//1000)%5==0
        obs={}
        for r,source in (("top",top),("bottom",bottom)):
            bag,header,m=source[t]
            quality=b.heading_quality(m) and int(m.nov_header.time_status)==180
            angle=c.wrap(-(m.heading+(NOMINAL_BOTTOM_TO_TOP_DEG if r=="bottom" else 0.)-anchor))
            good,innovation=gate(angle,f.utc(t),*last[r],integrate)
            guarded=quality and good
            # Holdout is invisible to candidate gate state and HF.
            if guarded and not holdout:last[r]=(angle,f.utc(t))
            obs[r]={"yaw_rad":math.radians(angle),"sigma_rad":math.radians(max(SIGMA_FLOOR_DEG,m.heading_stdev)),
              "quality":int(quality),"guard":int(guarded),"innovation_deg":innovation,
              "arrival":bag/1e9-base+1.}
        a,d=obs["top"],obs["bottom"]
        # Ensure a gyro bracket at time t is available before the actual release.
        events.append([event/1000+1.,a["arrival"],d["arrival"],a["yaw_rad"],d["yaw_rad"],
            a["sigma_rad"],d["sigma_rad"],a["quality"],d["quality"],a["guard"],d["guard"],int(holdout)])
        diag.append({"relative_replay_s":event/1000,"gps_epoch_ms":t,"holdout":holdout,"top":a,"bottom":d})
    # IMU: header, bag reception, actual measured acceleration and angular velocity.
    # Use monotonic acquisition timestamps; preserve receipt time for event release.
    imu=sorted(imu,key=lambda v:v[0]);clean=[]
    for v in imu:
        if clean and v[0]<=clean[-1][0]:raise RuntimeError("duplicate/nonmonotonic IMU header")
        clean.append(v)
    imur=[[h-base+1.,bag/1e9-base+1.,ax,ay,az,wx,wy,wz] for h,bag,ax,ay,az,wx,wy,wz in clean]
    if not imur or imur[0][0]>=1. or imur[-1][0]<events[-1][0]+.15:raise RuntimeError("insufficient IMU bracket")
    dt=[y[0]-x[0] for x,y in zip(imur,imur[1:])]
    if max(dt)>.15:raise RuntimeError(f"IMU gap exceeds diagnostic limit: {max(dt)}")
    write_csv(output/"imu.csv",["time_s","bag_time_s","ax","ay","az","wx","wy","wz"],imur)
    write_csv(output/"events.csv",["time_s","top_arrival_s","bottom_arrival_s","top_yaw_rad","bottom_yaw_rad",
       "top_sigma_rad","bottom_sigma_rad","top_quality","bottom_quality","top_guard","bottom_guard","holdout"],events)
    b.save(output/"gate-events.json",diag)
    report.update({"anchor_gps_epoch_ms":start,"anchor_top_azimuth_deg":float(anchor),"imu_count":len(imur),
      "heading_pairs":len(epochs),"event_count":len(events),"holdouts":sum(x[-1] for x in events),
      "imu_dt_s":b.describe(dt),"imu_gap_over_30ms":sum(x>.03 for x in dt),"gate_max_integral_gap_s":.1,"gate_deg":GATE_DEG,"sigma_floor_deg":SIGMA_FLOOR_DEG,
      "top_eligible":sum(x[9] and not x[-1] for x in events),
      "bottom_eligible_quality_only":sum(x[8] and not x[-1] for x in events),
      "bottom_eligible_guarded":sum(x[10] and not x[-1] for x in events),
      "frames":{"IMU":"imu_link (recorded); nominal level initial graph only","heading":"relative top-baseline gauge; identity yaw-factor extrinsic is experimental, not physical"},
      "scope":"Known anomaly reproduction, no independent truth, no LIO or GNSS position, no physical calibration or production promotion."})
    if report["holdouts"]<6 or report["top_eligible"]<20 or report["bottom_eligible_quality_only"]-report["bottom_eligible_guarded"]<10:
        raise RuntimeError("known anomaly replay input gate failed")
    report["csv_sha256"]={n:hashlib.sha256((output/n).read_bytes()).hexdigest() for n in ("imu.csv","events.csv","gate-events.json")}

def main():
    p=argparse.ArgumentParser();p.add_argument("--repo",type=Path,required=True);p.add_argument("--out",type=Path,required=True)
    a=p.parse_args();a.out.mkdir(parents=True,exist_ok=True)
    report={"source":c.OBJ,"schema_commit":b.PIN,"metadata_sha256":c.META_SHA,"window_s":[START_OFFSET,END_OFFSET],
       "physical_calibration_gate":False,"independent_reference_gate":False,"extract_gate":False}
    db=vfs=src=None
    try:
        raw=b.small(b.url(c.META))
        if hashlib.sha256(raw).hexdigest()!=c.META_SHA:raise RuntimeError("metadata changed")
        ts=b.make_store(a.repo);src=b.RangeSource(c.OBJ)
        db,vfs=b.connection(src,"s3_e3da")
        topics={name:(tid,kind) for tid,name,kind in db.execute("SELECT id,name,type FROM topics")}
        specs={}
        for r in ("top","bottom"):
            tid,kind=topics[f"/vehicle_8/novatel_{r}/heading2"]
            if kind!=b.NOV+"HEADING2":raise RuntimeError("heading type mismatch")
            specs[r]=(tid,kind)
        tid,kind=topics["/vehicle_8/novatel_top/rawimux"]
        if kind!="sensor_msgs/msg/Imu":raise RuntimeError("IMU type mismatch")
        specs["imu"]=(tid,kind)
        rows={"top":[],"bottom":[]};imu=[]
        for offset in range(START_OFFSET,END_OFFSET,CHUNK_S):
            t0=c.START+offset*10**9;t1=t0+CHUNK_S*10**9
            indexed,_=b.index_ids(db,t0,t1)
            selected=b.group_ids(db,indexed,{tid:450 if r=="imu" else 8 for r,(tid,_) in specs.items()})
            for r,(tid,kind) in specs.items():
                decoded=b.select_rows(db,ts,selected.get(tid,[]),kind)
                if r!="imu":rows[r].extend(decoded);continue
                for bag,h,m in decoded:
                    v=m.angular_velocity;acc=m.linear_acceleration
                    x=[acc.x,acc.y,acc.z,v.x,v.y,v.z]
                    if h is None or m.header.frame_id!="imu_link" or not all(math.isfinite(z) for z in x):raise RuntimeError("invalid IMU sample/frame")
                    imu.append((h,bag,*map(float,x)))
            print(f"offset={offset} range_bytes={src.fetched} requests={src.requests}",flush=True)
        build(rows,imu,a.out,report);report["extract_gate"]=True
    except Exception as ex:
        report["error"]=f"{type(ex).__name__}: {ex}";print(report["error"],flush=True)
    finally:
        if db is not None:db.close()
        if vfs is not None:vfs.unregister()
        if src is not None:report.update({"range_bytes":src.fetched,"range_requests":src.requests})
        b.save(a.out/"extract.json",report);print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report["extract_gate"] else 2

if __name__=="__main__":raise SystemExit(main())
