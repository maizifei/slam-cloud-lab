import json,sys
from pathlib import Path
a,b=map(Path,sys.argv[1:])
for f in ("dataset_manifest.txt","dataset.sha256","conversion.json","native_rate_audit.json","converted-metadata.yaml"):
    assert (a/f).read_bytes()==(b/f).read_bytes(), f"Prior input differs: {f}"
m=json.loads((b/"run13e1_sequence.json").read_text())
assert m["sequence"]=="stadtgarten_seq1" and not m["all_integrity_pass"]
for v in ("V0","R2","R3"):
    assert all(x is True for x in m["integrity"][v].values())
    assert m["paired"][v]["same_origin"] and m["paired"][v]["lio_equal_within_2cm"]
(a/"prior_reuse.json").write_text(json.dumps({"run_id":49515315198,"artifact_id":16894866129,"reused":["V0","R2","R3"],"repeat":["R0","R4","R5"],"exact_input_evidence":True},indent=2))
