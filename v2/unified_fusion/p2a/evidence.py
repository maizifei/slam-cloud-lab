"""Verify pinned historical artifact ZIPs and freeze compact, non-trajectory receipts."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import zipfile
import yaml

from reconstruct import LOCK, require, digest

def api(path):
    return subprocess.check_output(["gh","api","repos/"+os.environ["GITHUB_REPOSITORY"]+path])

def read_member(z, basename, required=True):
    names=[n for n in z.namelist() if Path(n).name==basename and not n.endswith("/")]
    if not names and not required:return None
    require(len(names)==1,f"{basename}: expected one member, got {names}")
    return json.loads(z.read(names[0]))

def download(name,q):
    meta=json.loads(api("/actions/artifacts/"+str(q["id"])))
    require((meta["name"],meta["workflow_run"]["id"],meta["workflow_run"]["head_sha"],meta["digest"],meta["expired"])==
            (name,q["run"],q["sha"],q["digest"],False),"artifact metadata mismatch "+name)
    raw=api("/actions/artifacts/"+str(q["id"])+"/zip")
    require("sha256:"+hashlib.sha256(raw).hexdigest()==q["digest"],"archive digest "+name)
    return zipfile.ZipFile(io.BytesIO(raw))

def baseline_gate(frozen, report, inventory, p1):
    rows={(r["dataset"],r["sequence"]):r for r in frozen["rows"]}
    actual={(r["dataset"],r["sequence"]):r for r in report["rows"]}
    require(len(rows)==len(actual)==17 and len(report["rows"])==17 and rows.keys()==actual.keys(),"17 case inventory")
    require(set(r["dataset"] for r in rows.values())=={"rtk-slam","msn-de","i2nav-robot"},"three legacy datasets")
    exceptions={("i2nav-robot","street02"),("i2nav-robot","building00")}
    require({k for k,r in actual.items() if not r["strict_association_pass"]}==exceptions,"historical association exception set")
    require({k for k,r in rows.items() if not r["strict_association_pass"]}==exceptions,"frozen exception set")
    index={str(x["run"]):x for x in inventory}
    cases=[]
    for k in sorted(rows):
        a,b=rows[k],actual[k]
        require(a["counts"]==b["counts"] and all(x==y and x>0 for x,y in b["counts"].values()),f"sample counts {k}")
        require(len(a["metrics"])==len(b["metrics"])==6 and a["metrics"].keys()==b["metrics"].keys(),f"six metrics {k}")
        for metric,t in b["metrics"].items():
            require(math.isclose(t["new"],a["metrics"][metric]["new"],abs_tol=1e-9,rel_tol=1e-10)
                    and math.isclose(t["old"],a["metrics"][metric]["old"],abs_tol=1e-9,rel_tol=1e-10)
                    and abs(t["new"]-t["old"])<=max(.01,.05*t["old"]),f"metric {k} {metric}")
        path=Path(b["source"]).parts
        require(len(path)>=4 and path[1] in index,f"historical source path {path}")
        match=[q for q in index[path[1]]["artifacts"] if q["name"]==path[2]]
        require(len(match)==1,f"source artifact {path}")
        cases.append(dict(dataset=k[0],sequence=k[1],recipe=k[0],run_id=int(path[1]),artifact=match[0],
                          source=b["source"],counts=b["counts"],metrics=b["metrics"],
                          identity=b["identity"],strict_association_pass=b["strict_association_pass"]))
    require(p1["representative_regression_pass"] is True and p1["promotion"] is False,"P1 receipt")
    require(len(p1["rows"])==3 and len({r["dataset"] for r in p1["rows"]})==3,"three P1 rows")
    alias={"rtk":"rtk-slam","msn":"msn-de","i2nav":"i2nav-robot"}
    for r in p1["rows"]:
        ds=alias[r["dataset"]]
        require(r["sequence"]==LOCK["recipes"][ds]["representative"],"P1 sequence")
        require(r["samples_pass"] is True and r["association_reported"] is True,"P1 must explicitly report association")
        q=rows[ds,r["sequence"]]
        require(len(r["checks"])==6 and len({(x["arm"],x["metric"]) for x in r["checks"]})==6,"P1 metric count")
        for x in r["checks"]:
            baseline=q["metrics"][x["arm"]+"_"+x["metric"]]["new"]
            require(abs(x["baseline"]-baseline)<=.000000501 and abs(x["current"]-baseline)<=max(.01,.05*baseline),"P1 precision")
    return cases

def compact(z):
    # Avoid uploading source bags, raw trajectories, reference positions, or credentials.
    names={"source-revisions.txt","binary-sha256.txt","fpv2-adapter-sha256.txt",
           "hf_core.yaml","adapter_params.yaml","params.yaml","adapter.yaml","experiment.yaml",
           "association_audit.json","execution-receipt.json","adapter_summary.json","fusion-result.json",
           "qualification.json","core.yaml","bundle.json","source-receipt.json","bundle-manifest.json","contract.json",
           "cache-fingerprints.txt"}
    matched={}
    for n in z.namelist():
        if Path(n).name in names:
            raw=z.read(n)
            item={"sha256":hashlib.sha256(raw).hexdigest(),"bytes":len(raw)}
            if Path(n).name in ("source-revisions.txt","binary-sha256.txt","fpv2-adapter-sha256.txt"):
                # These files contain only paths / revisions / digests in the historical recipes.
                item["text"]=raw.decode()
            if Path(n).suffix==".yaml":
                try:
                    y=yaml.safe_load(raw)
                    node=y.get("/rtk_hf_estimator",{}).get("ros__parameters",{}) if isinstance(y,dict) else {}
                    a=node.get("adapter",{})
                    keep=("gnss_quality_mode","alignment_policy","hold_clock_mode","gnss_rate_hz","factor_delay_s",
                          "min_samples","min_span","max_rmse","max_yaw_delta_deg","max_dt","recovery","pose_sigma",
                          "align_sigma","walk","post_lock_walk","min_sigma","fallback_sigma","gnss_huber","lio_huber")
                    item["launch_parameters"]={k:a[k] for k in keep if k in a}
                    item["sensor_params"]={k:node.get("sensor_params",{})[k] for k in ("imuRate","createStateEveryNthImuMeasurement") if k in node.get("sensor_params",{})}
                except (ValueError,TypeError,yaml.YAMLError) as exc:
                    item["parse_error"]=type(exc).__name__
            matched[n]=item
    return {"files":matched,"missing_classes":sorted(names-{Path(n).name for n in matched}),
            "runtime_parameter_readback":None,"optimized_factor_identity":None}

def main(out):
    out.mkdir(parents=True,exist_ok=False)
    receipts={}
    for n,q in LOCK["artifacts"].items():
        with download(n,q) as z:
            receipts[n]=compact(z)
            if n=="c3-b4-c-evidence":
                inventory=read_member(z,"inventory.json")
            if n=="c3-b4-d-report":
                report=read_member(z,"reproducibility.json")
            if n=="p1-d-acceptance":
                p1=read_member(z,"p1-d-gate.json")
    frozen=json.loads(Path("v2/benchmark_pair/c3/b4-d-results.json").read_text())
    cases=baseline_gate(frozen,report,inventory,p1)
    result=dict(pass_evidence_audit=True,case_count=17,metric_count=102,strict_pass=15,
                p1_explicit_association=3,cases=cases,artifact_receipts=receipts,
                full_unified_runtime_admitted=False,promotion=False)
    (out/"evidence-receipt.json").write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({k:v for k,v in result.items() if k not in ("cases","artifact_receipts")}))
if __name__=="__main__":
    main(Path(sys.argv[1]))
