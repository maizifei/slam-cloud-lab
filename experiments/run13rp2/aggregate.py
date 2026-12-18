#!/usr/bin/env python3
"""Conditional Campus regression screen: no pooling and no automatic promotion."""
import json,sys
from pathlib import Path
root,out=map(Path,sys.argv[1:])
ids=("C00","C10","C01","C11")
seqs=("06_1128_outdoor_campus","07_1128_outdoor_campus")
report={"scope":"historical MSN-DE regression; conditional ENU antenna reference, not independent truth","production_promotion_gate":False,"sequences":{}}
def one(root,name):
    paths=list(root.rglob(name));assert len(paths)==1,(name,len(paths))
    return json.loads(paths[0].read_text())
for seq in seqs:
    d=root/f"run13rp2-{seq}"
    r={"integrity_pass":False}
    try:
        q=one(d,"rp2_integrity.json");p=one(d,"paired_metrics.json")
        assert q["sequence"]==seq and q["all_pass"] and p["all_integrity_pass"] and p["reference_supported"]
        r.update(reference=q,cases={},gaps=p["gaps"])
        for v in ids:
            x=p["variants"][v];r["cases"][v]={**x["common_reference"],"fixed_reference":x["common_fixed_reference"],"world_step_max_m":x["global_jump"]["max_m"],"local_step_max_m":x["local_odom_jump"]["max_m"]}
        r["screening"]={}
        b=r["cases"]["C00"]
        keys=("rmse_3d","rmse_z","world_step_max_m")
        for v in ids[1:]:
            a=r["cases"][v];deltas={k:a[k]-b[k] for k in keys}
            tol={k:max(.05,.1*b[k]) for k in keys}
            r["screening"][v]={"deltas_m":deltas,"tolerances_m":tol,"within_conditional_nonregression":all(deltas[k]<=tol[k] for k in keys)}
        r["factorial"]=p["factorial"];r["integrity_pass"]=True
    except Exception as e:r["error"]=f"{type(e).__name__}: {e}"
    report["sequences"][seq]=r
report["complete_integrity_gate"]=all(x["integrity_pass"] for x in report["sequences"].values())
report["cross_scene_nonregression"]={v:report["complete_integrity_gate"] and all(x["screening"][v]["within_conditional_nonregression"] for x in report["sequences"].values()) for v in ids[1:]}
out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
print(json.dumps({k:v if k!="sequences" else {q:{t:x[t] for t in ("integrity_pass","cases","screening","error") if t in x} for q,x in v.items()} for k,v in report.items()},indent=2))
if not report["complete_integrity_gate"]:raise SystemExit(2)
