#!/usr/bin/env python3
"""Verify exact D-A inputs and C2 raw anchor evidence; no geometry inferred."""
import hashlib,json,math,sys
from pathlib import Path
inp,c2,control,out=map(Path,sys.argv[1:])
files={
 inp:{"extract.json":"8cb1518818b71998c5fc078f05db91054129a3c3ba01e03512603987acaa7a31",
      "imu.csv":"b42be69a85f467026684eb26bbad62ff919b0b89d1a600bedfc02ba2a632030f",
      "events.csv":"e4b4f369e7eeedaf152ca5840cb7e18ad2f7a24b147df64c88c9c9c62eed57e7",
      "gate-events.json":"12f915308b1a9b3e0351c8089b44f7f2f2c96b9d23697a03d74bf62a26b66fce"},
 c2:{"audit-full.json":"4bab289bceced2539b92cbc6eb6b87159e2ad792f0eec81183c0b42db84ece76",
     "top-heading.json":"9266b01797b70ae8b8c32839a19f0ca967e265b740ded986fe3ee12e9061236e",
     "bottom-heading.json":"7d7c906208883f06853b7b6f1ef3fada7c405489a5e84c7a3d4f7f34f8f29d4e"},
 control:{"da-result.json":"579bd5c730ea85ab2271397ab7bfd8dfd0ac438b9ed30007629f6bba236998c4",
          "da-trace.csv":"7a4a470a369c9a36434fc961c174c2107d20bcb38592171f0c0ee0ddd2a013a3",
          "da-receipts.csv":"f61a4658624d79c15da744d88befe80dfd694a164395f83d9ca856c592ed01df"}}
verified={}
for folder,entries in files.items():
    for name,sha in entries.items():
        actual=hashlib.sha256((folder/name).read_bytes()).hexdigest()
        if actual!=sha:raise RuntimeError(f"evidence hash mismatch {folder/name}")
        verified[str(folder/name)]=actual
e=json.loads((inp/"extract.json").read_text())
c=json.loads((c2/"audit-full.json").read_text())
assert e["extract_gate"] and c["count_gate"] and c["config_payload_gate"]
assert e["source"]==c["source_object"]
assert not e["physical_calibration_gate"] and not c["calibration_gate"]
epoch=e["anchor_gps_epoch_ms"]
a={}
for r in ("top","bottom"):
    rows=[x for x in json.loads((c2/f"{r}-heading.json").read_text()) if x["gps_epoch_ms"]==epoch]
    assert len(rows)==1 and rows[0]["strict_fixed_angle_sigma"] and rows[0]["time_status"]==180
    a[r]=rows[0]["heading_deg"]
assert abs(a["top"]-e["anchor_top_azimuth_deg"])<1e-10
# D-A's relative Top gauge expresses Bottom as -wrap(bottom+90 - top_anchor).
# D-B shifts only Bottom unary measurement by its actual single-epoch nominal
# relative yaw; graph initial state, decisions and all input timestamps unchanged.
off=math.remainder(-(a["bottom"]+90-a["top"]),360)
assert abs(off)<10
out.mkdir(parents=True,exist_ok=True)
(out/"bottom-anchor-offset-rad.txt").write_text(f"{math.radians(off):.17g}\n")
report={"anchor_epoch_ms":epoch,"top_azimuth_deg":a["top"],"bottom_azimuth_deg":a["bottom"],
 "bottom_nominal_relative_yaw_deg":off,"offset_rad":math.radians(off),"file_sha256":verified,
 "physical_calibration_gate":False,"independent_truth_gate":False,
 "note":"Single observed gauge anchor only; not a physical extrinsic or fitted production heading offset. D-A fixed gate decisions and input stream are unchanged."}
(out/"db-input-contract.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report,indent=2))
