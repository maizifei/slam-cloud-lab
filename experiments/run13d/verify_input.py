"""Verify both Open-sky inputs against successful B3 extractions and conversion."""
import hashlib
import json
import os
from pathlib import Path
E = Path("evidence/run13d")
E.mkdir(parents=True, exist_ok=True)
seq = os.environ["MSN_SEQUENCE"]
p = Path("evidence/run13b")
expected = json.loads(Path("experiments/run13d/b3_input_manifest.json").read_text())[seq]
actual = json.loads((p/"input_audit.json").read_text())
assert all(actual[k] == v for k,v in expected["input_audit"].items()), "B3 recording/physical calibration or conversion counts differed"
ext = json.loads(Path("evidence/run13a/extraction.json").read_text())
assert sorted(ext,key=lambda x:x["path"]) == sorted(expected["source_extraction"],key=lambda x:x["path"]), "B3 raw extraction differs"
with (p/"rtk_matches.json").open("rb") as f:
    actual_hash = hashlib.file_digest(f,"sha256").hexdigest()
assert actual_hash == expected["rtk_matches_sha256"], "B3 causal GNSS matching changed"
(E/"input_verified.json").write_text(json.dumps({"sequence":seq,"b3_artifact_id":expected["b3_artifact_id"],"input_audit":expected["input_audit"],"rtk_matches_sha256":actual_hash,"source_extraction_verified":True},indent=2))
print("Verified identical B3 sources, conversion counts, extrinsics and matched GNSS epochs")
