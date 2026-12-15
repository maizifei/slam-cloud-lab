import json,sys
from pathlib import Path
prior,repaired,root=map(Path,sys.argv[1:])
old=json.loads(prior.read_text())
assert not old["all_integrity_pass"]
for seq,m in old["sequences"].items():
    if seq=="stadtgarten_seq1":continue
    assert m["all_integrity_pass"]
    p=root/f"run13e1-{seq}";p.mkdir(parents=True,exist_ok=True)
    (p/"run13e1_sequence.json").write_text(json.dumps(m,indent=2))
files=list(repaired.rglob("run13e1_sequence.json"))
assert len(files)==1, "No complete repaired SG1 report"
m=json.loads(files[0].read_text());assert m["sequence"]=="stadtgarten_seq1"
p=root/"run13e1-stadtgarten_seq1";p.mkdir(parents=True,exist_ok=True)
(p/"run13e1_sequence.json").write_text(json.dumps(m,indent=2))
