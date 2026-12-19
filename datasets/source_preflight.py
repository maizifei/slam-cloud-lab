#!/usr/bin/env python3
"""Read-only remote-source preflight using previously tested acquisition code."""
import argparse, json, os, pathlib, subprocess, sys, urllib.request, time, hashlib
p=argparse.ArgumentParser();p.add_argument("dataset");p.add_argument("checkout",type=pathlib.Path);p.add_argument("out",type=pathlib.Path);a=p.parse_args()
R=pathlib.Path(__file__).resolve().parent
d=next(d for d in json.loads((R/"registry.json").read_text())["datasets"] if d["id"]==a.dataset)
s=d["source"];a.out=a.out.resolve();a.out.parent.mkdir(parents=True,exist_ok=True)
if a.dataset=="rtk-slam":
    rows=[]
    for seq in [*s["files"],s["additional_sequence"]]:
        q=seq["sequence"];u=f'https://huggingface.co/api/datasets/Willyzw/rtk-slam-dataset/tree/{s["revision"]}/ros2/{q}'
        for k in range(3):
            try:
                with urllib.request.urlopen(u,timeout=45) as resp: ls=json.load(resp)
                break
            except Exception:
                if k==2:raise
                time.sleep(3)
        row=next(x for x in ls if x["path"]==f"ros2/{q}/{q}.db3")
        lfs=row["lfs"];assert lfs["oid"]==seq["sha256"] and lfs["size"]>0
        if "bytes" in seq:assert lfs["size"]==seq["bytes"]
        rows.append({"sequence":q,"bytes":lfs["size"],"sha256":lfs["oid"]})
    a.out.write_text(json.dumps({"revision":s["revision"],"files":rows},indent=2)+"\n")
elif a.dataset=="msn-de":
    # No archive contents are downloaded; pinned reader checks all 34 names and lengths.
    script="import sys,json;sys.path.insert(0,'experiments/run13c');from remote_split import manifest;print(json.dumps(manifest()))"
    proc=subprocess.run([sys.executable,"-c",script],cwd=a.checkout,check=True,capture_output=True,text=True)
    rows=json.loads(proc.stdout);assert len(rows)==s["parts"]
    a.out.write_text(json.dumps(rows,indent=2)+"\n")
else:
    # Exact original fingerprint, not the generic provider's normalized manifest hash.
    subprocess.run(["bash","i2nav/recover_manifest.sh"],cwd=a.checkout,check=True,capture_output=True)
    path=a.checkout/"report/source.json";raw=path.read_bytes()
    actual=hashlib.sha256(raw).hexdigest()
    # Historical cache identity is GitHub Actions hashFiles(single file), not raw file SHA256.
    aggregate=hashlib.sha256(hashlib.sha256(raw).digest()).hexdigest()
    selected=json.loads(raw)
    a.out.write_text(json.dumps({"file_sha256":actual,"hashfiles_sha256":aggregate,"expected_hashfiles_sha256":s["source_manifest_hashfiles_sha256"],"selected":[{"path":x["Path"],"bytes":x["Size"]} for x in selected]},indent=2)+"\n")
    print("Source file SHA256",actual,"hashFiles-compatible",aggregate)
    assert aggregate==s["source_manifest_hashfiles_sha256"],"OneDrive manifest fingerprint changed; no automatic re-pin"
print(a.dataset,"remote source metadata verified")
