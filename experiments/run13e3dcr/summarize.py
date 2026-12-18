#!/usr/bin/env python3
"""Audit causal policy receipts independently and compare 3-D state/bias metrics."""
import csv,json,math,collections,statistics,sys
from pathlib import Path
out,inp,db=map(Path,sys.argv[1:])
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def load(p):return json.loads(p.read_text())
def wrap(x):return math.remainder(x,2*math.pi)
def deg(x):return math.degrees(float(x))
def metric(v):return {"n":len(v),"rms_deg":math.sqrt(statistics.mean(x*x for x in v)),"max_abs_deg":max(map(abs,v))}
def rms(v):return math.sqrt(statistics.mean(x*x for x in v))
old=load(db/"db-result.json");anchor=load(out/"dc-input-contract.json")["bottom_relative_gauge_offset_rad"]
tr=read(out/"dc-trace.csv");rc=read(out/"dc-receipts.csv");st=read(out/"dc-states.csv");gt=read(out/"dc-gates.csv")
events={float(x["time_s"]):x for x in read(inp/"events.csv")}
imu=read(inp/"imu.csv")
# Independent quaternion integration to the observation timestamp, in recorded order.
def qmul(a,b):
    w,x,y,z=a;v,i,j,k=b
    return (w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v)
def step(q,w,dt):
    n=math.sqrt(sum(x*x for x in w));h=n*dt/2
    v=math.sin(h)/n if n else dt/2
    return qmul(q,(math.cos(h),*(x*v for x in w)))
def qyaw(q):
    w,x,y,z=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
first=next(k for k,x in enumerate(imu) if float(x["time_s"])>=1)
p=(1.,0.,0.,0.);epochs=iter(sorted(events));e=next(epochs,None);pred={}
for a,b in zip(imu[first:],imu[first+1:]):
    t,u=float(a["time_s"]),float(b["time_s"])
    assert 0<u-t<=.1
    w=[(float(a[k])+float(b[k]))/2 for k in ("wx","wy","wz")]
    while e is not None and e<=u:
        assert e>=t
        p=step(p,w,e-t);pred[e]=qyaw(p);t=e;e=next(epochs,None)
    p=step(p,w,u-t)
assert len(pred)==len(events)
cases=list(dict.fromkeys(x["case"] for x in tr));controls=("off","top_guard","bottom_guard","bottom_relative_tight","top_tight")
assert len(cases)==13 and tuple(cases[:5])==controls
by={m:{float(x["epoch_s"]):x for x in tr if x["case"]==m} for m in cases}
common=sorted(set.intersection(*(set(x) for x in by.values())))
assert len(common)==9 and len(tr)==9*len(cases)
counts={m:dict(collections.Counter(x["status"] for x in rc if x["case"]==m)) for m in cases}
oldrows=read(db/"db-trace.csv");oldrc=read(db/"db-receipts.csv")
regression={};metrics={};errors={}
state={m:[x for x in st if x["case"]==m] for m in cases}
def gravity(x):
    r,p=float(x["roll_rad"]),float(x["pitch_rad"])
    return (-math.sin(p),math.sin(r)*math.cos(p),math.cos(r)*math.cos(p))
def angle(a,b):return deg(math.acos(max(-1,min(1,sum(x*y for x,y in zip(a,b))))))
def row_at(m,t):
    x=min(state[m],key=lambda x:abs(float(x["key_s"])-t))
    assert abs(float(x["key_s"])-t)<1e-6
    return x
for m in cases:
    xs=[by[m][t] for t in common]
    assert all(0<=float(x["key_s"])-float(x["epoch_s"])<=.025 for x in xs)
    ys=[deg(wrap(float(x["posterior_yaw_rad"])-float(x["top_proxy_rad"]))) for x in xs]
    fault=[v for t,v in zip(common,ys) if 4<=t<=41]
    rows=state[m];times=[float(x["key_s"]) for x in rows]
    assert len(rows)>100 and all(a<b for a,b in zip(times,times[1:]))
    bg=[tuple(deg(x[k]) for k in ("bgx_rad_s","bgy_rad_s","bgz_rad_s")) for x in rows]
    tilts=[angle(gravity(row_at(m,float(x["key_s"]))),gravity(row_at("off",float(by["off"][t]["key_s"])))) for t,x in zip(common,xs)]
    recovery_rows=[x for x in rows if 41<=float(x["key_s"])<=46.2]
    steps=[abs(deg(wrap(float(b["yaw_rad"])-float(a["yaw_rad"])))) for a,b in zip(recovery_rows,recovery_rows[1:])]
    mid=[v[2] for v,t in zip(bg,times) if 6<=t<=41]
    metrics[m]={"all":metric(ys),"fault":metric(fault),"recovery":metric([v for t,v in zip(common,ys) if t>41]),
        "hold_median_bgz_deg_s":statistics.median(mid),"max_bg_norm_deg_s":max(math.sqrt(sum(x*x for x in v)) for v in bg),
        "max_tilt_difference_vs_off_at_holdouts_deg":max(tilts),"rms_tilt_difference_vs_off_at_holdouts_deg":rms(tilts),
        "max_abs_roll_deg":max(abs(deg(x["roll_rad"])) for x in rows),"max_abs_pitch_deg":max(abs(deg(x["pitch_rad"])) for x in rows),
        "max_adjacent_logged_yaw_step_recovery_deg":max(steps)}
    errors[m]=[{"dataset_s":t+84,"yaw_error_deg":v,"tilt_difference_vs_off_deg":tilt} for t,v,tilt in zip(common,ys,tilts)]
    if m in controls:
        ref={float(x["epoch_s"]):x for x in oldrows if x["case"]==m}
        err=max(abs(deg(wrap(float(by[m][t]["posterior_yaw_rad"])-float(ref[t]["posterior_yaw_rad"])))) for t in common)
        assert err<=.1 and abs(metrics[m]["all"]["rms_deg"]-old["metrics"][m]["all"]["rms_deg"])<=.05
        assert [x for x in rc if x["case"]==m]==[x for x in oldrc if x["case"]==m],m
        regression[m]={"max_posterior_diff_deg":err}
    else:
        g=[x for x in gt if x["case"]==m];r=[x for x in rc if x["case"]==m]
        assert len(g)==len(r)==36
        top=m.startswith("top");rx="top" if top else "bottom"
        n=3 if "online3" in m else 2;ramp="_ramp" in m
        streak=used=0;last=None;accepted=[]
        for z,receipt in zip(g,r):
            t=float(z["epoch_s"]);event=events[t];release=float(z["release_key_s"])
            assert event["holdout"]=="0" and release>=max(t+.08,float(event[rx+"_arrival_s"]))
            assert float(receipt["epoch_s"])==t and float(receipt["release_key_s"])==release
            yaw=wrap(float(event[rx+"_yaw_rad"])-(0 if top else anchor))
            inn=wrap(yaw-pred[t]);sigma=float(event[rx+"_sigma_rad"])
            assert abs(wrap(float(z["yaw_rad"])-yaw))<1e-9
            assert abs(wrap(float(z["predicted_rad"])-pred[t]))<1e-8
            assert abs(wrap(float(z["innovation_rad"])-inn))<1e-8
            if last is not None and t-last>2.1:streak=used=0
            last=t
            raw_ok=math.isfinite(sigma) and 0<sigma<=.1
            if event[rx+"_quality"]!="1" or not raw_ok or abs(inn)>math.radians(10):
                streak=used=0
                status="quality_rejected" if event[rx+"_quality"]!="1" else "sigma_rejected" if not raw_ok else "innovation_rejected"
            else:
                streak+=1
                if streak<n:status="confirmation_wait"
                else:status="buffered";used+=1
            assert z["status"]==receipt["status"]==status,(m,t,z,receipt,status)
            assert int(z["streak"])==streak and int(z["accepted_in_track"])==used
            s=sigma*(4 if ramp and used==1 else 2 if ramp and used==2 else 1) if status=="buffered" else 0
            assert abs(float(z["base_sigma_rad"])-sigma)<1e-12
            cap=.4 if ramp else .1
            assert abs(float(z["base_sigma_cap_rad"])-.1)<1e-12 and abs(float(z["effective_sigma_cap_rad"])-cap)<1e-12
            assert 0<=s<=cap and abs(float(z["used_sigma_rad"])-s)<1e-12
            assert abs(float(receipt["sigma_rad"])-s)<1e-12
            if status=="buffered":accepted.append(t);assert abs(wrap(float(receipt["yaw_rad"])-yaw))<1e-12
        assert len(accepted)==(36-n+1 if top else 4 if n==2 else 2),(m,accepted)
        if not top:
            assert all(not 4<=t<=41 for t in accepted)
            assert min(t for t in accepted if t>41)==(43 if n==2 else 44)
        metrics[m]["accepted_epochs_s"]=accepted
# Audit actual GraphManager factor receipts, not just policy requests.
statuses=collections.Counter();deltas=[];actual=[]
for line in (out/"dc-graph.log").read_text().splitlines():
    if "HF_E3_YAW_FACTOR," not in line:continue
    vals=line.split("HF_E3_YAW_FACTOR,",1)[1].split(",")
    if len(vals)!=8:continue
    status,t,key_t,delta,key,yaw,sigma,huber=vals
    statuses[status]+=1
    if status=="buffered":
        assert abs(float(delta))<=.02500001 and float(sigma)>0 and float(huber)>0
        deltas.append(float(delta)*1000)
        actual.append((float(t),float(yaw),float(sigma)))
assert set(statuses)=={"buffered"},statuses
expected=[(float(x["epoch_s"]),float(x["yaw_rad"]),float(x["sigma_rad"])) for x in rc if x["status"]=="buffered"]
assert len(actual)==len(expected)==sum(x.get("buffered",0) for x in counts.values())
for a,b in zip(actual,expected):
    assert abs(a[0]-b[0])<1e-8 and abs(wrap(a[1]-b[1]))<1e-12 and abs(a[2]-b[2])<1e-12,(a,b)
# Prove at least one deliberately diluted factor exceeds the original raw cap,
# and every such factor reached the audited native HF buffer.
inflated=[v for v in actual if v[2]>.1]
assert inflated and all(v[2]<=.4 for v in inflated)
report={"scope":"Same D-A relative-gauge slice, no LIO/GNSS position, no independent attitude truth. Tilt relative to off is a sensitivity metric, not error.",
 "regression_gate":True,"causal_gate_audit":True,"sigma_contract_gate":True,
 "effective_sigma_above_raw_ceiling_count":len(inflated),"raw_sigma_ceiling_rad":.1,"ramp_effective_ceiling_rad":.4,"controls":regression,"common_holdouts":common,
 "metrics":metrics,"receipts":counts,"holdout_errors":errors,"factor_statuses":dict(statuses),"max_abs_association_ms":max(map(abs,deltas)),
 "physical_calibration_gate":False,"independent_truth_gate":False,"production_promotion_gate":False}
(out/"dc-result.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps({k:v for k,v in report.items() if k!="holdout_errors"},indent=2))
