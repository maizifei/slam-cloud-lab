"""Check native 10 Hz timing from the official RTK status sidecar."""
import sys,json
from pathlib import Path
import numpy as np
import yaml
r=np.loadtxt(sys.argv[1])
assert len(r)>100 and np.isfinite(r).all() and np.all(np.diff(r[:,0])>0)
dt=np.diff(r[:,0]);med=float(np.median(dt))
assert .09<=med<=.11, f"unexpected RTK median cadence {med}"
cfg=yaml.safe_load(Path("config/rtk_slam/experiment.yaml").read_text())
assert cfg["gnss"]["rate_hz"]==10 and cfg["gnss"]["accepted_quality_codes"]==[4]
x={"rtk_rows":int(len(r)),"rtk_fixed":int(np.sum(r[:,4]==4)),"native_median_dt_s":med,"native_p95_dt_s":float(np.quantile(dt,.95)),"native_max_dt_s":float(dt.max()),"gnss_rate_hz":10,"quality_code":4}
(Path(sys.argv[2])/"native_rate_audit.json").write_text(json.dumps(x,indent=2))
print(x)
