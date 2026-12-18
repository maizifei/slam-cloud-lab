#!/usr/bin/env python3
import json,sys
from pathlib import Path
root,out=map(Path,sys.argv[1:3]);seqs=sys.argv[3:]
report=dict(sequences={},production_promotion_gate=False,scope="paired conditional mechanism A/B, never independent product truth")
for seq in seqs:
    p=list((root/f"run13rp3-{seq}").rglob("rp3_result.json"))
    if len(p)!=1:report["sequences"][seq]={"integrity_pass":False,"error":"missing or multiple result files"};continue
    r=json.loads(p[0].read_text());assert r['sequence']==seq
    report['sequences'][seq]=r
report["complete_integrity_gate"]=all(x.get("integrity_pass") for x in report["sequences"].values())
report["candidate_nonregression"]=report["complete_integrity_gate"] and all(x["control_reproduction_pass"] and all(v for v in x["screening"].values() if v is not None) for x in report["sequences"].values())
out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
print(json.dumps({k:v if k!="sequences" else {s:{t:x[t] for t in ('integrity_pass','reference_scope','cases','control_reproduction','screening','meaningful_peak_reduction','error') if t in x} for s,x in v.items()} for k,v in report.items()},indent=2))
if not report["complete_integrity_gate"]:raise SystemExit(2)
