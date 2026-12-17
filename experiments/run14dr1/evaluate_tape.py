#!/usr/bin/env python3
import json,csv,pathlib,sys,re,yaml
import numpy as np
O=pathlib.Path("evidence/run14dr1/tape");base=pathlib.Path("baseline_c/run14c")
fit=json.loads((O/"baseline_c_map_enu_calibration.json").read_text())
raw=np.loadtxt(O/"localization_imu.tum",ndmin=2);hf=np.loadtxt(O/"hf/traj_online.txt",ndmin=2)
hflocal=np.loadtxt(O/"hf/hf_local.tum",ndmin=2);c=np.loadtxt(base/"localization_imu.tum",ndmin=2)
for x in [raw,hf,hflocal,c]:
    assert x.shape[1]==8 and np.isfinite(x).all() and np.all(np.diff(x[:,0])>0)
R=np.array(fit["R_enu_map"]);t=np.array(fit["t_enu_map_m"])
lever=np.array(yaml.safe_load(open("config/rtk_slam/experiment.yaml"))["frames"]["t_imu_base_m"])
q=raw[:,4:8];q=q/np.linalg.norm(q,axis=1,keepdims=True)
rotlever=lever+2*np.cross(q[:,:3],np.cross(q[:,:3],lever)+q[:,3:4]*lever)
rawp=(raw[:,1:4]+rotlever)@R.T+t
sys.path.insert(0,str(pathlib.Path("data/eval/eval").resolve()))
from readers import read_ground_truth
from coords import convert_extracted_points_to_utm
from metrics import se3_errors
gt=read_ground_truth("data/eval/ground_truth/construction_seq2.csv")
def evaluate(ts,pos,name):
    rows=[];assoc=[]
    for g in gt:
        i=int(np.argmin(abs(ts-g["timestamp"])));dt=float(ts[i]-g["timestamp"])
        if abs(dt)>.2:continue
        u=convert_extracted_points_to_utm([{"position":pos[i].copy()}],fit["origin_llh"])[0]
        e=u["position"]-g["position"]
        rows.append(dict(point_id=g["id"],environment=g["env"],timestamp=g["timestamp"],dt_s=dt,dx_m=float(e[0]),dy_m=float(e[1]),dz_m=float(e[2]),error_xy_m=float(np.linalg.norm(e[:2])),error_3d_m=float(np.linalg.norm(e))))
        assoc.append({"extracted_point":u,"gt_point":g})
    def stats(rows):
        if not rows:return {"count":0}
        return {"count":len(rows),"rmse_3d_m":float(np.sqrt(np.mean([r["error_3d_m"]**2 for r in rows]))),"rmse_xy_m":float(np.sqrt(np.mean([r["error_xy_m"]**2 for r in rows]))),"rmse_z_m":float(np.sqrt(np.mean([r["dz_m"]**2 for r in rows]))),"max_3d_m":max(r["error_3d_m"] for r in rows)}
    if rows:
        with (O/(name+"_checkpoint_errors.csv")).open("w") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    return {"absolute":stats(rows),"per_environment":{env:stats([r for r in rows if r["environment"]==env]) for env in sorted(set(g["env"] for g in gt))},"se3_diagnostic":se3_errors(assoc)}
def compare(a,b,tol=.07):
    i=np.clip(np.searchsorted(b[:,0],a[:,0]),1,len(b)-1);i=np.where(abs(b[i,0]-a[:,0])<abs(b[i-1,0]-a[:,0]),i,i-1)
    ok=abs(a[:,0]-b[i,0])<=tol;err=a[ok,1:4]-b[i[ok],1:4]
    return {"pairs":int(ok.sum()),"rmse_3d_m":float(np.sqrt(np.mean(np.sum(err**2,axis=1)))),"rmse_z_m":float(np.sqrt(np.mean(err[:,2]**2)))}
summ=json.loads((O/"hf/adapter_summary.json").read_text())
log=(O/"hf.log").read_text(errors="replace")
rows=re.findall(r"HF_DIAG_FACTOR,MapAbsolute,([0-9.]+),(buffered|association_rejected|buffer_rejected),([^,\n]+),([^,\n]+)",log)
counts={k:sum(row[1]==k for row in rows) for k in ["buffered","association_rejected","buffer_rejected"]}
converted=json.loads(pathlib.Path("evidence/run13e1/construction_seq2/conversion.json").read_text())
n=converted["written"]["/livox/lidar"]
r={"raw_localization":evaluate(raw[:,0],rawp,"raw"),"hf":evaluate(hf[:,0],hf[:,1:4],"hf"),
"c_baseline":json.loads((base/"metrics.json").read_text())["absolute_fixed_map_transform"],"raw_vs_c":compare(raw,c),"hf_map_vs_raw":compare(raw,hflocal),
"adapter":summ,"factor_diagnostics":counts,"buffered_fraction":counts["buffered"]/max(1,summ["lio_submitted"]),
"raw_coverage":len(raw)/n,"hf_samples":len(hf),"hf_max_gap_s":float(np.max(np.diff(hf[:,0]))),"hf_tail_difference_s":float(hf[-1,0]-raw[-1,0]),
"fixed_map_reference_key_rows":max(0,len((O/"hf/reference_alignment.csv").read_text().splitlines())-1),"gnss_used_online":False}
r["operational_pass"]=bool(summ["map_only"] and summ["map_initialized"] and not summ["heading_locked"] and summ["gnss_submitted"]==0 and r["raw_coverage"]>=.97 and r["buffered_fraction"]>=.95 and r["hf_max_gap_s"]<.5 and abs(r["hf_tail_difference_s"])<1 and r["hf"]["absolute"]["count"]==16 and r["raw_localization"]["absolute"]["count"]==16 and r["fixed_map_reference_key_rows"]==0)
r["precision_pass"]=bool(r["operational_pass"] and r["raw_vs_c"]["rmse_3d_m"]<.001 and r["raw_localization"]["absolute"]["rmse_3d_m"]<.15 and r["hf"]["absolute"]["rmse_3d_m"]<=.20 and r["hf"]["absolute"]["max_3d_m"]<=.50 and r["hf_map_vs_raw"]["rmse_3d_m"]<=.15 and np.max(np.linalg.norm(hflocal[:,1:4],axis=1))<1000)
(O/"metrics.json").write_text(json.dumps(r,indent=2)+"\n");print(json.dumps(r,indent=2))

