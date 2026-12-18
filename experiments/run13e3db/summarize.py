#!/usr/bin/env python3
"""Compare exact controls, full optimized bias history, and diagnostic interventions."""
import collections,csv,json,math,statistics,sys
from pathlib import Path
out,inp,control=map(Path,sys.argv[1:])
def load(p):return json.loads(p.read_text())
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def deg(x):return math.degrees(float(x))
def wrap(x):return math.remainder(x,2*math.pi)
def metric(v):
    return {"n":len(v),"rms_deg":math.sqrt(sum(x*x for x in v)/len(v)),"max_abs_deg":max(map(abs,v))} if v else {"n":0}
cases=("off","top_guard","bottom_fixed_only","bottom_guard","bottom_relative","bottom_tight","bottom_relative_tight","bottom_confirm3","top_tight")
tr=read(out/"db-trace.csv");rc=read(out/"db-receipts.csv");st=read(out/"db-states.csv")
old=load(control/"da-result.json");oldrows=read(control/"da-trace.csv")
src=load(inp/"extract.json");anchor=load(out/"db-input-contract.json")
events={float(x["time_s"]):x for x in read(inp/"events.csv")}
by={r:{float(x["epoch_s"]):x for x in tr if x["case"]==r} for r in cases}
common=sorted(set.intersection(*(set(x) for x in by.values())))
assert len(common)==9 and len(tr)==len(common)*len(cases),len(common)
counts={r:dict(collections.Counter(x["status"] for x in rc if x["case"]==r)) for r in cases}
metrics={};bias={};errors={}
for m in cases:
    xs=[by[m][t] for t in common]
    assert all(0<=float(x["key_s"])-float(x["epoch_s"])<=.025 for x in xs)
    d=[deg(wrap(float(x["posterior_yaw_rad"])-float(x["top_proxy_rad"]))) for x in xs]
    # S3 t = local replay t + 84; fault occurs S3 88-125, hence replay t=4-41.
    fault=[(t,v) for t,v in zip(common,d) if 4<=t<=41]
    a=statistics.mean(t for t,v in fault);b=statistics.mean(v for t,v in fault)
    slope=sum((t-a)*(v-b) for t,v in fault)/sum((t-a)**2 for t,v in fault)
    metrics[m]={"all":metric(d),"fault_holdout":metric([v for t,v in fault]),
        "recovery_holdout":metric([v for t,v in zip(common,d) if t>41]),
        "fault_signed_slope_deg_per_s":slope}
    errors[m]=[{"dataset_s":t+84,"graph_t":float(x["key_s"]),"signed_error_deg":v} for t,x,v in zip(common,xs,d)]
    rows=[x for x in st if x["case"]==m]
    times=[float(x["key_s"]) for x in rows]
    assert len(rows)>100 and all(a<b for a,b in zip(times,times[1:]))
    def nearest(t):
        x=min(rows,key=lambda x:abs(float(x["key_s"])-t))
        return {"key_s":float(x["key_s"]),"bg_xyz_deg_s":[deg(x[k]) for k in ("bgx_rad_s","bgy_rad_s","bgz_rad_s")],
            "ba_xyz_m_s2":[float(x[k]) for k in ("bax_m_s2","bay_m_s2","baz_m_s2")],
            "rpy_deg":[deg(x[k]) for k in ("roll_rad","pitch_rad","yaw_rad")]}
    mid=[deg(x["bgz_rad_s"]) for x in rows if 6<=float(x["key_s"])<=41]
    bias[m]={"before_first_factor":nearest(1.8),"after_second_factor":nearest(3.3),
             "end_of_hold":nearest(41.),"after_recovery":nearest(46.),
             "hold_median_bgz_deg_s":statistics.median(mid),
             "hold_bgz_minmax_deg_s":[min(mid),max(mid)]}
    for x in [q for q in rc if q["case"]==m and q["status"]=="buffered"]:
        t=float(x["epoch_s"]);z=events[t]
        assert z["holdout"]=="0"
        is_top=m.startswith("top");r="top" if is_top else "bottom"
        target=float(z[r+"_yaw_rad"])
        if m in ("bottom_relative","bottom_relative_tight"):target=wrap(target-anchor["offset_rad"])
        assert abs(wrap(float(x["yaw_rad"])-target))<1e-12
        assert abs(float(x["sigma_rad"])-float(z[r+"_sigma_rad"]))<1e-12
# Controls must be exact receipts and reproduce the original results within numerical tolerance.
regression={}
for r in cases[:4]:
    original=old["metrics_vs_top_proxy"][r]
    err=abs(metrics[r]["all"]["rms_deg"]-original["rms_deg"])
    assert counts[r]==old["receipts"][r],(r,counts[r],old["receipts"][r])
    assert err<=0.05,(r,err)
    ref={float(x["epoch_s"]):x for x in oldrows if x["case"]==r}
    max_yaw_diff=max(abs(deg(wrap(float(by[r][t]["posterior_yaw_rad"])-float(ref[t]["posterior_yaw_rad"])))) for t in common)
    assert max_yaw_diff<=0.1,(r,max_yaw_diff)
    regression[r]={"rms_diff_deg":err,"max_posterior_diff_deg":max_yaw_diff}
for r in ("bottom_relative","bottom_tight","bottom_relative_tight"):
    assert counts[r]==counts["bottom_guard"]
assert counts["top_tight"]==counts["top_guard"]
assert counts["bottom_confirm3"].get("confirmation_wait",0)==4
assert counts["bottom_confirm3"].get("buffered",0)==2
log=(out/"db-graph.log").read_text()
statuses=collections.Counter();deltas=[]
for line in log.splitlines():
    if "HF_E3_YAW_FACTOR," not in line:continue
    vals=line.split("HF_E3_YAW_FACTOR,",1)[1].split(",")
    if len(vals)!=8:continue
    status,t,key_t,delta,key,yaw,sigma,huber=vals
    statuses[status]+=1
    if status=="buffered":
        assert abs(float(delta))<=.02500001 and float(sigma)>0 and float(huber)>0
        deltas.append(float(delta)*1000)
assert len(deltas)==sum(x.get("buffered",0) for x in counts.values())
report={"scope":"D-A exact slice, same actual HF graph; all values relative Top holdout proxy, not independent truth",
        "regression_gate":True,"control_regression":regression,"common_holdout_count":len(common),
        "metrics":metrics,"optimized_bias":bias,"holdout_errors":errors,
        "actual_factor_statuses":dict(statuses),"max_abs_association_ms":max(map(abs,deltas)),
        "receipts":counts,"physical_calibration_gate":False,"independent_truth_gate":False,"production_promotion_gate":False,
        "diagnostic_note":"Tight initial gyro-bias prior 0.001 vs 0.1 rad/s; same random walk, not frozen bias. Relative gauge shift and confirmation3 are diagnostic controls, not product tuning."}
(out/"db-result.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps({k:v for k,v in report.items() if k not in ("holdout_errors",)},indent=2))
