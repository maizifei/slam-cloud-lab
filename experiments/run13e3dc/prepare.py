#!/usr/bin/env python3
"""Verify D-B controls and exact D-A input. Recompute each receiver's own relative anchor."""
import hashlib,json,sys,math
from pathlib import Path
inp,db,out=map(Path,sys.argv[1:])
expected={
 inp:{"extract.json":"8cb1518818b71998c5fc078f05db91054129a3c3ba01e03512603987acaa7a31","imu.csv":"b42be69a85f467026684eb26bbad62ff919b0b89d1a600bedfc02ba2a632030f","events.csv":"e4b4f369e7eeedaf152ca5840cb7e18ad2f7a24b147df64c88c9c9c62eed57e7","gate-events.json":"12f915308b1a9b3e0351c8089b44f7f2f2c96b9d23697a03d74bf62a26b66fce"},
 db:{"db-result.json":"ab192107a142beda1633b481f36fcddf20918658370439bfb62386822ca90479"}}
expected[db].update({"db-trace.csv":"4016b79d14b9a5d02bfc9a991d3894f6340e6461e15e2f1beef0b34dd70f3ef6","db-receipts.csv":"b1fee9bb527f3a0c2d37748c15033726992124ae0f5470d4747c3b23f952e21d","db-states.csv":"32585b7f510c52b91cbc0a6eea96d391e35801c04470f288a349866885204573","db-input-contract.json":"cad58602c0a2628615a2641449d875e1ac9b0789e32becc1ba60261e1c191948"})
verified={}
for folder,files in expected.items():
    for name,sha in files.items():
        h=hashlib.sha256((folder/name).read_bytes()).hexdigest()
        assert h==sha,(folder,name,h)
        verified[str(folder/name)]=h
ref=json.loads((db/"db-result.json").read_text())
assert ref["regression_gate"] and not ref["physical_calibration_gate"] and not ref["independent_truth_gate"]
a=json.loads((db/"db-input-contract.json").read_text())
assert a["anchor_epoch_ms"]==json.loads((inp/"extract.json").read_text())["anchor_gps_epoch_ms"]
assert abs(a["offset_rad"]-math.radians(math.remainder(-(a["bottom_azimuth_deg"]+90-a["top_azimuth_deg"]),360)))<1e-14
# In the original relative Top gauge, subtracting this recorded anchor offset is
# algebraically the receiver's own anchor difference. No Top stream enters Bottom gate.
out.mkdir(parents=True,exist_ok=True)
(out/"bottom-anchor-offset-rad.txt").write_text(f"{a['offset_rad']:.17g}\n")
report={"file_sha256":verified,"anchor_epoch_ms":a["anchor_epoch_ms"],"bottom_relative_gauge_offset_rad":a["offset_rad"],"calibration_gate":False,"truth_gate":False,"scope":"pre-existing receiver relative anchor; no physical extrinsic, no absolute heading initialization"}
(out/"dc-input-contract.json").write_text(json.dumps(report,indent=2)+"\n")
print(json.dumps(report,indent=2))
