#!/usr/bin/env python3
"""Read real HF receipts; only Top-relative holdout consistency, not accuracy."""
import csv,json,math,sys,collections
from pathlib import Path
root=Path(sys.argv[1]);inp=Path(sys.argv[2])
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
tr=read(root/"da-trace.csv");receipts=read(root/"da-receipts.csv")
e=json.loads((inp/"extract.json").read_text())
assert e["extract_gate"] and not e["physical_calibration_gate"]
cases=("off","top_guard","bottom_fixed_only","bottom_guard")
by={r:{float(x["epoch_s"]):x for x in tr if x["case"]==r} for r in cases}
common=sorted(set.intersection(*(set(x) for x in by.values())))
assert len(common)>=6,common
def wrap(x):return math.remainder(x,2*math.pi)
def stats(v):
    v=sorted(v);return {"n":len(v),"rms_deg":math.sqrt(sum(x*x for x in v)/len(v)),"max_abs_deg":max(map(abs,v))}
counts={r:dict(collections.Counter(x["status"] for x in receipts if x["case"]==r)) for r in cases}
assert counts["off"].get("buffered",0)==0
assert counts["top_guard"].get("buffered",0)>=.95*e["top_eligible"]
assert counts["bottom_fixed_only"].get("buffered",0)>=.95*e["bottom_eligible_quality_only"]
assert counts["bottom_guard"].get("buffered",0)>=.95*e["bottom_eligible_guarded"]
assert counts["bottom_guard"].get("quality_or_innovation_rejected",0)>=10
metrics={}
for r in cases:
    xs=[by[r][t] for t in common]
    assert all(0<=float(x["key_s"])-float(x["epoch_s"])<=.025 for x in xs)
    err=[math.degrees(wrap(float(x["posterior_yaw_rad"])-float(x["top_proxy_rad"]))) for x in xs]
    metrics[r]=stats(err)
log=(root/"da-graph.log").read_text()
buffered=[];statuses=collections.Counter()
for line in log.splitlines():
    if "HF_E3_YAW_FACTOR," not in line:continue
    vals=line.split("HF_E3_YAW_FACTOR,",1)[1].split(",")
    if len(vals)!=8:continue
    status,t,key_t,delta,key,yaw,sigma,huber=vals
    statuses[status]+=1
    if status=="buffered":
        assert abs(float(delta))<=.02500001 and float(sigma)>0 and float(huber)>0
        buffered.append(float(delta)*1000)
assert len(buffered)==sum(x.get("buffered",0) for x in counts.values())
report={"scope":"Actual HF GraphManager with real IMU/heading in a relative gauge; known S3 anomaly reproduction. Top withheld observations are a correlated diagnostic, not independent truth.",
    "common_holdout_count":len(common),"metrics_vs_top_proxy":metrics,"receipts":counts,"actual_factor_statuses":dict(statuses),
    "max_abs_association_ms":max(map(abs,buffered)) if buffered else None,
    "physical_calibration_gate":False,"independent_attitude_truth_gate":False,"full_lio_gnss_hf_replay":False,
    "promotion_gate":False}
(root/"da-result.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report,indent=2))
