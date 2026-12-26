"""Restore legacy sources in a detached worktree; never mutate candidate runtime."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
LOCK = json.loads((HERE / "recipe-lock.json").read_text())

def require(ok, message):
    if not ok:
        raise ValueError(message)

def digest(p):
    with Path(p).open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()

def run(*args, cwd=None, capture=False):
    return subprocess.run(list(map(str, args)), check=True, cwd=cwd,
                          stdout=subprocess.PIPE if capture else None).stdout

def git_file(repo, ref, path):
    return run("git", "-C", repo, "show", f"{ref}:{path}", capture=True).decode()

def resolve(dataset, sequence, mode):
    require(dataset in LOCK["recipes"], "unknown dataset")
    q = LOCK["recipes"][dataset]
    require(sequence == q["representative"], "unknown representative")
    require(mode == "source-only", "P2-A only permits source audit")
    return q

def files(root):
    return {str(p.relative_to(root)):digest(p) for p in sorted(root.rglob("*"))
            if p.is_file() and ".git" not in p.relative_to(root).parts}

def upstream(root, name, url, sha):
    dst = root / "ws/src" / name
    dst.mkdir(parents=True)
    run("git", "init", "-q", dst)
    run("git", "-C", dst, "fetch", "--depth=1", url, sha)
    run("git", "-C", dst, "checkout", "--detach", "FETCH_HEAD")
    require(run("git","-C",dst,"rev-parse","HEAD",capture=True).decode().strip()==sha,name)
    return dst

def reconstruct(repo, root, out, ds, q):
    import yaml
    workflow = git_file(repo, q["workflow_ref"], q["workflow_path"])
    historical = yaml.safe_load(workflow)
    commands = [line.strip().split()[1:] for line in workflow.splitlines()
                if re.fullmatch(r"python3 .*\.py (ws/src/hf|ws/src/super-lio|scripts/replay.sh)", line.strip())]
    require(commands == q["patches"], "workflow patch order changed")
    require(LOCK["hf"] in workflow and LOCK["lio"] in workflow, "upstream pins")
    src = Path("adapter/rtk_hf_adapter")
    extended = ds in ("rtk-slam","msn-de","fpv2")
    steps = []
    def patch(*args):
        steps.append({"command": list(args), "script_sha256": digest(root / args[0])})
        run(sys.executable, *args, cwd=root)
    hf = upstream(root,"hf","https://github.com/leggedrobotics/holistic_fusion.git",LOCK["hf"])
    lio = upstream(root,"super-lio","https://github.com/Liansheng-Wang/Super-LIO.git",LOCK["lio"])
    pre_inline = None
    if extended:
        if ds != "rtk-slam":
            patch("experiments/run13b/patch_rate.py")
        patch("experiments/run13e2c/overlay.py")
        if ds == "fpv2":
            # Execute exactly the pinned historical inline adapter patch (before HF patches).
            inline = workflow.split("python3 - <<'PY'\n")[1].split("\n          PY")[0]
            inline = "\n".join(s[10:] for s in inline.splitlines())
            require("adapter/rtk_hf_adapter/src/estimator.cpp" in inline and "gnss_rate_==2.0" in inline,
                    "unexpected FPV2 inline patch")
            run(sys.executable, "-c", inline, cwd=root)
            pre_inline = digest(root/src/"src/estimator.cpp")
            steps.append({"command":"FPV2 inline 2Hz patch","script_sha256":hashlib.sha256(inline.encode()).hexdigest()})
    for script, arg in commands:
        patch(script,arg)
    if ds == "i2nav-robot":
        patch("i2nav/prepare_hf_quality_adapter.py")
        src = Path("i2nav_hf_overlay/src/rtk_hf_adapter")
    if ds == "mag4d":
        patch("v2/data/mag4d/prepare_hf_overlay.py")
        src = Path("ws/src/rtk_hf_adapter")
    require(digest(root/src/"src/estimator.cpp")==q["sha_cpp"],f"{ds} replay estimator")
    require(digest(root/src/"src/gnss_quality.h")==q["sha_gate"],f"{ds} gate header")
    # Render policy parameters independently of dataset calibration. Unknown calibrations
    # are deliberately not inferred from the old RTK template.
    cfg = yaml.safe_load((root/"config/rtk_slam/experiment.yaml").read_text())
    cfg["gnss"]["rate_hz"] = q["GNSS"]
    if ds=="i2nav-robot":
        cfg["initialize"].update(minimum_fixed_samples=10,minimum_horizontal_span_m=5.,
                                 max_horizontal_fit_rmse_m=.6,max_subwindow_yaw_difference_deg=12.,
                                 max_pair_time_difference_s=.035)
        cfg["gnss"].update(recovery_consecutive_fixes=2,min_sigma_enu_m=[.1,.1,.3],fallback_sigma_enu_m=[1.,1.,2.])
    if ds=="mag4d":
        cfg["initialize"].update(minimum_fixed_samples=20,minimum_horizontal_span_m=30.,
                                 max_horizontal_fit_rmse_m=20.,max_subwindow_yaw_difference_deg=15.,
                                 max_pair_time_difference_s=.08)
        cfg["gnss"].update(recovery_consecutive_fixes=1,min_sigma_enu_m=[.1,.1,.3],fallback_sigma_enu_m=[10.,10.,20.])
    if ds=="fpv2":
        cfg["initialize"].update(max_pair_time_difference_s=.06,max_horizontal_fit_rmse_m=.6,max_subwindow_yaw_difference_deg=12.)
    with tempfile.TemporaryDirectory() as td:
        inp, dst = Path(td)/"cfg.yaml", Path(td)/"render.yaml"
        inp.write_text(yaml.safe_dump(cfg))
        run(sys.executable,"scripts/render_params.py",inp,dst,td,q["variant"],cwd=root)
        node=yaml.safe_load(dst.read_text())["/rtk_hf_estimator"]["ros__parameters"]
    core=yaml.safe_load((root/"config/rtk_slam/hf_core.yaml").read_text())["/rtk_hf_estimator"]["ros__parameters"]
    core["sensor_params"].update(node.get("sensor_params",{}))
    a=node["adapter"]
    if ds=="i2nav-robot": a["gnss_quality_mode"]="recovery"
    if ds=="fpv2":
        core["sensor_params"].update(imuRate=100.,createStateEveryNthImuMeasurement=4)
        a["factor_delay_s"]=.08
    code=(root/src/"src/estimator.cpp").read_text()
    def param(name):
        if name in a:return a[name]
        v=re.search(r'declare_parameter\("adapter\.'+name+r'",(?:std::string\(")?([^")]+)',code)
        require(v is not None,"missing parameter: "+name)
        return v.group(1)
    check=dict(stride=core["sensor_params"]["createStateEveryNthImuMeasurement"],IMU=core["sensor_params"]["imuRate"],
               quality=param("gnss_quality_mode"),alignment=param("alignment_policy"),delay=float(param("factor_delay_s")),
               init_max_dt=a["max_dt"],precheck_fixes=a["recovery"])
    for k,v in check.items():
        require(v==(float(q[k]) if k=="delay" else q[k]),f"{ds}: {k} {v} vs {q[k]}")
    for k in ("antenna","base","output_dir"):a.pop(k,None)
    # Complete effective source manifests, including tracked and newly added headers.
    for label,path in (("hf",hf),("super_lio",lio),("adapter",root/src)):
        (out/(label+"-files.json")).write_text(json.dumps(files(path),indent=2)+"\n")
        if label!="adapter":
            (out/(label+".patch")).write_bytes(run("git","-C",path,"diff","HEAD",capture=True))
    (out/"derived-policy.json").write_text(json.dumps({"adapter":a,"hf_core":core,"scope":"template+historical launch overrides, not process readback or calibration"},indent=2)+"\n")
    receipt=dict(dataset=ds,representative=q["representative"],source=q["source"],workflow_ref=q["workflow_ref"],
                 workflow_sha256=hashlib.sha256(workflow.encode()).hexdigest(),hf=LOCK["hf"],lio=LOCK["lio"],patches=steps,
                 sha_cpp=q["sha_cpp"],sha_gate=q["sha_gate"],fpv2_pre_startup_sha256=pre_inline,
                 parameters=check,compiled=False,promotion=False,pass_source_audit=True)
    (out/"receipt.json").write_text(json.dumps(receipt,indent=2)+"\n")
    print(json.dumps(receipt),flush=True)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--dataset",required=True)
    p.add_argument("--sequence",required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--mode",default="source-only")
    a=p.parse_args()
    q=resolve(a.dataset,a.sequence,a.mode)
    repo=Path(run("git","rev-parse","--show-toplevel",capture=True).decode().strip())
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    with tempfile.TemporaryDirectory() as temp:
        root=Path(temp)/"legacy"
        run("git","-C",repo,"worktree","add","--detach",root,q["source"])
        try:
            reconstruct(repo,root,out,a.dataset,q)
        finally:
            run("git","-C",repo,"worktree","remove","--force",root)
if __name__=="__main__":
    main()
