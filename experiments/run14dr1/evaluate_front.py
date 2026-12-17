#!/usr/bin/env python3
import json,pathlib
from audit import load,stats,compare,C,O,init_lines
front=O/"front";a=load(front/"localization_imu.tum");c=load(C/"localization_imu.tum")
r=dict(front=stats(a),front_vs_c=compare(a,c),init=init_lines(front/"localization.log"))
r["repeatability_pass"]=bool(r["front"]["samples"]>=5702 and r["front_vs_c"]["pairs"]>=5700 and r["front_vs_c"]["rmse_m"]<=.20 and r["front"]["max_norm_m"]<1000)
(front/"repeatability.json").write_text(json.dumps(r,indent=2)+"\n");print(json.dumps(r,indent=2))
