#!/usr/bin/env python3
"""Summarize immutable candidate/control comparisons, explicitly exclude incomplete jobs."""
import json,math,sys
from pathlib import Path
root=Path(sys.argv[1]);out=Path(sys.argv[2])
SEQS=("construction_seq1","construction_seq2","stadtgarten_seq1")
IDS=("C00","C10","C01","C11")
def read_one(d,name):
    paths=list(d.rglob(name))
    if len(paths)!=1:raise ValueError(f"{name}: expected one file, found {len(paths)}")
    return json.loads(paths[0].read_text())
def collect(seq):
    d=root/f"run13rp1-{seq}";r={"integrity_pass":False}
    try:
        x=read_one(d,"factorial_metrics.json")
        delivery=read_one(d,"sensor_delivery_audit.json")
        assoc=read_one(d,"association_audit.json")
        gate=read_one(d,"explicit_gate_audit.json")
        if x["sequence"]!=seq:raise ValueError("sequence mismatch")
        r["integrity_pass"]=bool(x["all_integrity_pass"] and delivery["all_pass"] and assoc["strict_pass"] and gate["all_pass"])
        r["cases"]={}
        for k in IDS:
            m=x["variants"][k]
            z={q:float(m["all"][q]) for q in ("rmse_3d","rmse_xy","rmse_z")}
            z.update(control_count=m["all"]["n"],correction_max_m=float(m["correction"]["position_m"]["max"]),correction_p95_m=float(m["correction"]["position_m"]["p95"]))
            assert all(math.isfinite(q) for q in z.values())
            r["cases"][k]=z
        r["factorial"]=x["factorial"]
    except Exception as e:r["integrity_pass"]=False;r["error"]=f"{type(e).__name__}: {e}"
    return r
report={"scope":"historical regression sequences not used to choose E2C parameters; not independent new datasets or product certification","sequences":{q:collect(q) for q in SEQS}}
valid=[x for x in report["sequences"].values() if x["integrity_pass"]]
report["complete_integrity_gate"]=len(valid)==len(SEQS)
report["screening"]={}
for k in IDS[1:]:
    checks=[]
    for q,x in report["sequences"].items():
        if not x["integrity_pass"]:continue
        b,c=x["cases"]["C00"],x["cases"][k]
        # Provisional experiment screening, not product acceptance. Preserve metric units.
        tol=dict(rmse_3d=max(.03,.05*b["rmse_3d"]),rmse_z=max(.03,.10*b["rmse_z"]),correction_max_m=max(.05,.10*b["correction_max_m"]))
        deltas={m:c[m]-b[m] for m in tol}
        nonreg=all(deltas[m]<=tol[m] for m in tol)
        benefit=(b["rmse_3d"]-c["rmse_3d"]>=max(.02,.1*b["rmse_3d"]) or b["correction_max_m"]-c["correction_max_m"]>=max(.03,.2*b["correction_max_m"]))
        checks.append(dict(sequence=q,delta_m=deltas,tolerance_m=tol,within_nonregression=nonreg,meaningful_benefit=benefit))
    report["screening"][k]=dict(checks=checks,eligible_for_next_stage=report["complete_integrity_gate"] and all(x["within_nonregression"] for x in checks) and sum(x["meaningful_benefit"] for x in checks)>=2)
report["production_promotion_gate"]=False
out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
print(json.dumps(report,indent=2,allow_nan=False))
if not report["complete_integrity_gate"]:raise SystemExit(2)
