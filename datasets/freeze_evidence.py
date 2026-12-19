#!/usr/bin/env python3
"""Persist only small public source metadata and aggregate benchmark evidence, not raw sidecars."""
import hashlib,json,pathlib,shutil
SRC=pathlib.Path("checkpoint-scratch")
DEST=pathlib.Path("datasets/evidence/2026-12-19")
spec=[
 ("rtk",50272214737,"rp1r-summary",["run13rp1-summary.json"]),
 ("msn",50297367483,"rp2-summary",["run13rp2-summary.json"]),
 ("i2nav-compare",50501904089,"access-07-e-comparison",["comparison.json"]),
 ("i2nav-prepare",50501904089,"access-07-e-prepare-evidence",["contract.json","conversion.json","sha256.json"]),
 ("i2nav-source",50461169521,"access-06-a-building00",["manifest.json","source.json"]),
 ("msn-inventory",49437366387,"run13c1-campus-inventory",["volume_manifest.json","archive_members.json","selection.json"])
]
DEST.mkdir(parents=True,exist_ok=True)
records=[]
for key,run,artifact,names in spec:
    for name in names:
        found=list((SRC/key).rglob(name));assert len(found)==1,(key,name,len(found))
        src=found[0];assert src.stat().st_size<=4*1024*1024,(key,name,"too large")
        obj=json.loads(src.read_text())
        # The only permitted files are public inventory JSON and computed metrics/contract.
        dest=DEST/key/name;dest.parent.mkdir(parents=True,exist_ok=True)
        shutil.copyfile(src,dest)
        with dest.open("rb") as stream: digest=hashlib.file_digest(stream,"sha256").hexdigest()
        records.append({"run_id":run,"artifact":artifact,"file":str(dest.relative_to(DEST)),"sha256":digest,"bytes":dest.stat().st_size})
src=DEST/"i2nav-source/source.json"
old=hashlib.sha256(hashlib.sha256(src.read_bytes()).digest()).hexdigest()
assert old=="3af3cc3ac04e672a1c23a774efbac7f23d63586caf69a518a3d19a27122c248f","archived historical manifest hashFiles differs"
(DEST/"provenance.json").write_text(json.dumps(records,indent=2)+"\n")
print(f"Safely staged {len(records)} allowlisted metadata/aggregate files; no sensor data or sidecars")
