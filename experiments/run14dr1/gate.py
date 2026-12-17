#!/usr/bin/env python3
import pathlib,json
p=pathlib.Path("evidence/run14dr1")
t=json.loads((p/"tape/metrics.json").read_text())
f=json.loads((p/"front/repeatability.json").read_text())
r=dict(tape_operational_pass=t["operational_pass"],tape_precision_pass=t["precision_pass"],standalone_repeatability_pass=f["repeatability_pass"],live_fusion_validated=False,run14e_ready=False)
(p/"gate.json").write_text(json.dumps(r,indent=2)+"\n");print(r)
assert r["tape_precision_pass"] and r["standalone_repeatability_pass"],"D-R1 isolation gate failed; do not add GNSS"
