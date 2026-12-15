"""Checkpoint-paired regression. Separate execution integrity from promotion."""
import csv,json,math,sys
from pathlib import Path
SEQ=("construction_seq2","construction_seq1","stadtgarten_seq1","stadtgarten_seq2")
VARIANTS=("R0","V0","R2","R3","R4","R5")
HIST=Path(__file__).with_name("history.json")
def read(p):return json.loads(p.read_text())
def write(p,d):
    p.write_text(json.dumps(d,indent=2,allow_nan=False))
def screen(a,b):
    out={}
    def add(k,x,y,margin):
        out[k]={"candidate":x,"control":y,"margin":margin,"non_regression":None if x is None or y is None else bool(x<=y+margin)}
    for k in ("rmse_3d","rmse_xy","rmse_z"):
        y=b["all"][k];add(k,a["all"][k],y,max(.02,.05*y))
    for group,k in (("fixed","rmse_3d"),("nonfixed","rmse_z")):
        add(group,a["by_rtk_quality"][group][k],b["by_rtk_quality"][group][k],.02)
    add("correction",a["correction"]["position_m"]["max"],b["correction"]["position_m"]["max"],.05)
    add("rotation",a["correction"]["rotation_deg"]["max"],b["correction"]["rotation_deg"]["max"],.5)
    add("local_step",a["odom_step"]["max_m"],b["odom_step"]["max_m"],.05)
    add("world_step",a["world_step"]["max_m"],b["world_step"]["max_m"],.05)
    out["factor_coverage"]={"candidate":a["factors"]["GNSS_fixed"]["buffered"],"control":b["factors"]["GNSS_fixed"]["buffered"],
      "non_regression":a["factors"]["GNSS_fixed"]["buffered"]>=.8*b["factors"]["GNSS_fixed"]["buffered"]}
    for i,(g,h) in enumerate(zip(a["gaps_min_5s"],b["gaps_min_5s"])):
        assert (g["start_s"],g["end_s"])==(h["start_s"],h["end_s"])
        if g["recovered"] and h["recovered"]:
            for w in ("rtk_return_20s","until_next_gap"):
                add(f"gap_{i}_{w}",g["recovery_quality"][w]["position_m"]["max"],h["recovery_quality"][w]["position_m"]["max"],.05)
    return out
def seq_report(root,seq):
    import numpy as np
    import yaml
    hist=read(HIST)[seq];cv=read(root/"conversion.json")
    active=cv["terminal_empty_audit"]["active_lidar_count"]
    expected=hist["R0"]["expected_lio_scans"]
    result={"sequence":seq,"variants":{},"integrity":{},"paired":{},"performance":{},"history":hist,"rate_audit":read(root/"native_rate_audit.json"),"conversion":cv,"promotion":False}
    lios={};origins={};params={}
    for v in VARIANTS:
        d=root/v;check={};result["integrity"][v]=check
        try:
            m=read(d/"run10_metrics.json");result["variants"][v]=m
            ids=m["all"]["ids"]
            lio=np.loadtxt(d/"lio_local.tum",ndmin=2);online=np.loadtxt(d/"traj_online.txt",ndmin=2)
            lios[v]=lio;origins[v]=read(d/"enu_origin.json")
            params[v]=yaml.safe_load((d/"adapter_params.yaml").read_text())["/rtk_hf_estimator"]["ros__parameters"]
            check.update(replay_pass=(d/"status.txt").read_text().strip()=="pass",
                correct_sequence=m["sequence"]==seq,checkpoint_complete=len(ids)==m["total_checkpoints"]==hist["R0"]["all"]["n"] and set(ids)==set(hist["R0"]["all"]["ids"]),
                active_lio_coverage=m["expected_lio_scans"]==expected and m["lio_samples"]>=.98*active,
                heading_locked=bool(m["adapter"]["heading_locked"]),
                finite_monotonic=bool(all(np.isfinite(x).all() and np.all(np.diff(x[:,0])>0) for x in (lio,online))),
                no_association_rejects=all(x["association_rejected"]==0 and x["buffer_rejected"]==0 for x in m["factors"].values()),
                full_lio_input_accounting=cv["written"]["/livox/lidar"]+cv["invalid_lidar_count"]==cv["input"]["/livox/lidar"],
                native_rate=params[v]["adapter"].get("gnss_rate_hz",10)==10)
            if v in ("R0","V0","R4","R5"):
                pairs=list(csv.DictReader((d/"c1_gnss_pairs.csv").open()))
                factors=list(csv.DictReader((d/"factor_events.csv").open()))
                gnss={float(x["measurement_timestamp"]) for x in factors if x["measurement"]=="GNSS_fixed" and x["status"]=="buffered"}
                ts=[float(x["timestamp"]) for x in pairs]
                check.update(pairs_valid_98pct=bool(pairs) and sum(int(x["pair_valid"]) for x in pairs)>=.98*len(pairs),
                   pairs_ordered=all(x<y for x,y in zip(ts,ts[1:])),
                   pairs_causal=all(float(x["timestamp"])<=float(x["process_t"]) for x in pairs),
                   no_probe=all(not int(x["probe"]) for x in pairs),
                   submitted_pairs_match={float(x["timestamp"]) for x in pairs if int(x["submitted"])}==gnss)
            if v in ("V0","R4","R5"):check["quality_logged"]=m["quality"]["rows"]>0
        except Exception as e:check["error"]=str(e);check["complete"]=False
    if len(result["variants"])==len(VARIANTS) and len(lios)==len(VARIANTS) and len(params)==len(VARIANTS):
        base=lios["R0"];p3=params["R3"]["adapter"]
        for v in VARIANTS:
            a=lios[v];lo=max(a[0,0],base[0,0]);hi=min(a[-1,0],base[-1,0]);t=base[(base[:,0]>=lo)&(base[:,0]<=hi),0]
            e=np.stack([np.interp(t,a[:,0],a[:,i])-np.interp(t,base[:,0],base[:,i]) for i in (1,2,3)],axis=1)
            rmse=float(np.sqrt(np.mean(np.sum(e**2,axis=1)))) if len(e) else None
            # Exact hash is preferred; report small measured scheduling variation instead of treating it as fusion change.
            result["paired"][v]={"same_lio_hash":result["variants"][v]["lio_sha256"]==result["variants"]["R0"]["lio_sha256"],
                "common_lio_samples":len(t),"lio_common_position_rmse_m":rmse,
                "lio_equal_within_2cm":rmse is not None and rmse<=.02 and len(t)>=.98*len(base),
                "same_origin":bool(np.allclose(origins[v],origins["R0"],rtol=0,atol=1e-8))}
        for v,clock in (("R4","legacy"),("R5","raw_entry_trusted_exit")):
            p=params[v]["adapter"];diff={k for k in set(p)|set(p3) if p.get(k)!=p3.get(k) and k!="output_dir"}
            result["integrity"][v]["isolated_c5_overlay"]=diff=={"gnss_quality_mode","hold_clock_mode","c1_diagnostics"} and p["gnss_quality_mode"]=="recovery" and p["hold_clock_mode"]==clock
        for a,b in (("R5","R0"),("R4","R0"),("R5","V0"),("R4","V0"),("R3","V0"),("R5","R3"),("R4","R3"),("R3","R2"),("R5","R4")):
            try:result["performance"][f"{a}_vs_{b}"]=screen(result["variants"][a],result["variants"][b])
            except Exception as e:result["performance"][f"{a}_vs_{b}"]={"error":str(e)}
    result["historical_replay"]={}
    for v in ("R0","V0"):
        if v in result["variants"]:
            m=result["variants"][v];h=hist[v];result["historical_replay"][v]={"same_lio_hash":m["lio_sha256"]==h["lio_sha256"],"rmse_delta":{k:m["all"][k]-h["all"][k] for k in ("rmse_3d","rmse_xy","rmse_z")}}
    result["all_integrity_pass"]=len(result["paired"])==len(VARIANTS) and all(all(x is True for x in c.values()) for c in result["integrity"].values()) and all(d["lio_equal_within_2cm"] and d["same_origin"] for d in result["paired"].values())
    write(root/"run13e1_sequence.json",result)
    print(json.dumps({"sequence":seq,"integrity":result["integrity"],"paired":result["paired"],"rmse":{v:m["all"] for v,m in result["variants"].items()}},indent=2))
    return result["all_integrity_pass"]
def aggregate(root,out):
    r={"sequences":{},"missing":[],"promotion":False,"pooled":{}}
    for seq in SEQ:
        paths=list((root/f"run13e1-{seq}").rglob("run13e1_sequence.json"))
        if len(paths)!=1:r["missing"].append(seq);continue
        r["sequences"][seq]=read(paths[0])
    for v in VARIANTS:
        m=[x["variants"][v] for x in r["sequences"].values() if v in x["variants"]]
        if len(m)!=4:continue
        n=sum(x["all"]["n"] for x in m)
        r["pooled"][v]={"n":n,**{k:math.sqrt(sum(x["all"]["n"]*x["all"][k]**2 for x in m)/n) for k in ("rmse_3d","rmse_xy","rmse_z")}}
    r["all_integrity_pass"]=not r["missing"] and len(r["pooled"])==len(VARIANTS) and all(x["n"]==87 for x in r["pooled"].values()) and all(x["all_integrity_pass"] for x in r["sequences"].values())
    write(out,r);print(json.dumps({"pooled":r["pooled"],"missing":r["missing"],"all_integrity_pass":r["all_integrity_pass"]},indent=2))
    return r["all_integrity_pass"]
if __name__=="__main__":
    ok=aggregate(Path(sys.argv[2]),Path(sys.argv[3])) if sys.argv[1]=="--aggregate" else seq_report(Path(sys.argv[1]),sys.argv[2])
    sys.exit(0 if ok else 1)
