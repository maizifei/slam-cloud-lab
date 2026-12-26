"""Check reconstructed source receipts and exact evidence set without claiming native replay."""
import json
from pathlib import Path
import sys
from reconstruct import LOCK,require

root=Path(sys.argv[1])
e=json.loads((root/"p2a-evidence"/"evidence-receipt.json").read_text())
require(e["pass_evidence_audit"] is True and e["case_count"]==17 and e["metric_count"]==102 and e["strict_pass"]==15,"evidence")
rows=[]
for ds,q in LOCK["recipes"].items():
    p=root/("p2a-source-"+ds)
    s=json.loads((p/"receipt.json").read_text())
    require(s["dataset"]==ds and s["sha_cpp"]==q["sha_cpp"] and s["sha_gate"]==q["sha_gate"] and s["pass_source_audit"] is True,ds)
    require(all((p/(f+"-files.json")).is_file() for f in ("hf","super_lio","adapter")),"missing manifests")
    if ds=="fpv2":
        a=e["artifact_receipts"]["v2-c6-f2b1-C2"]["files"]
        text=[v["text"] for n,v in a.items() if Path(n).name=="fpv2-adapter-sha256.txt"]
        require(len(text)==1 and text[0].split()[0]==s["fpv2_pre_startup_sha256"],"FPV2 historical pre-startup adapter digest")
    rows.append(s)
out=dict(p2a_source_and_evidence_pass=True,tracks=len(rows),legacy_cases=17,legacy_metrics=102,
         historical_strict_association=15,p1_explicit_association=3,full_17_unified_replay_pass=False,
         native_compiled=False,promotion=False,ready_for_p2b_implementation=True,
         limitations=["Process parameter readback and actual optimized factor IDs not recovered by source audit.",
                      "Mag4D dependencies observed where recorded; no complete transitive dependency lock.",
                      "FPV2 recorded candidate and Mag4D diagnostic only.",
                      "Historical association exceptions retained."],
         source_receipts=rows)
Path("p2a-acceptance.json").write_text(json.dumps(out,indent=2)+"\n")
print(json.dumps({k:v for k,v in out.items() if k!="source_receipts"}))
