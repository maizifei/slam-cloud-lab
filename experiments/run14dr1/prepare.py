#!/usr/bin/env python3
import hashlib,json,pathlib,shutil,subprocess,yaml
p=pathlib.Path("prior_product"); b=pathlib.Path("baseline_c/run14c");out=pathlib.Path("evidence/run14dr1/tape");out.mkdir(parents=True,exist_ok=True)
sha="cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5"
assert hashlib.sha256((p/"map.pcd").read_bytes()).hexdigest()==sha
m=json.loads((p/"map_manifest.json").read_text());assert m["map_sha256"]==sha and m["native_relocation_load_pass"]
metrics=json.loads((b/"metrics.json").read_text());assert metrics["operational_pass"] and metrics["matched"]==16
fit=json.loads((b/"map_enu_calibration.json").read_text());assert fit["map_sha256"]==sha and not fit["query_data_used_for_calibration"]
for name in ["map_enu_calibration.json","initial_hypothesis.json","localization.yaml","metrics.json","checkpoint_errors.csv"]:
    shutil.copy2(b/name,out/("baseline_c_"+name))
shutil.copy2(b/"localization.yaml",out/"localization.yaml")
params=yaml.safe_load((out/"localization.yaml").read_text())["/**"]["ros__parameters"]
assert not params["lio.map.save_map"] and not params["lio.relocation.update_map"]
subprocess.run(["python3","scripts/render_params.py","config/rtk_slam/experiment.yaml",str(out/"adapter_params.yaml"),str((out/"hf").resolve()),"baseline"],check=True)
d=yaml.safe_load((out/"adapter_params.yaml").read_text());p=d["/rtk_hf_estimator"]["ros__parameters"]
p["extrinsics"]["worldFrame"]="prior_map"
p["adapter"].update({"map_only":True,"map_to_enu_yaw_deg":fit["yaw_deg"],"map_to_enu_translation":fit["t_enu_map_m"],"factor_delay_s":0.08})
(out/"adapter_params.yaml").write_text(yaml.safe_dump(d))
core=yaml.safe_load(open("config/rtk_slam/hf_core.yaml"));p=core["/rtk_hf_estimator"]["ros__parameters"]
p["graph_params"]["optimizeReferenceFramePosesWrtWorld"]=False
p["sensor_params"]["createStateEveryNthImuMeasurement"]=4
(out/"hf_core.yaml").write_text(yaml.safe_dump(core))
(out/"hf").mkdir(exist_ok=True)
(out/"hf"/"enu_origin.json").write_text(json.dumps(fit["origin_llh"])+"\n")
print("Frozen B/C inputs validated; HF world=prior_map, no reference alignment, no GNSS")
