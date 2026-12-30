"""Metadata-only source check. Never downloads sensor payloads; never changes source locks."""
import argparse
import hashlib
import json
import os
import runpy
import subprocess
import tempfile
from pathlib import Path
from datasets.cli import ROOT, CATALOG, read, require, lookup, validate, LEGACY

def pinned_document(reg, key):
    p = reg["provenance"][key]
    rev = f"{p['commit']}:{p['path']}"
    got = subprocess.check_output(["git","rev-parse",rev],cwd=ROOT,text=True).strip()
    require(got == p["blob_sha"], "source lock Git blob mismatch")
    return json.loads(subprocess.check_output(["git","show",rev],cwd=ROOT))

def metadata_check(expected, rows):
    """Compare exact locked names, size and provider hashes without asserting payload identity."""
    index = {}
    for row in rows:
        path = row["path"]
        require(path not in index, "duplicate remote filename")
        index[path] = row
    require(len({x["path"] for x in expected}) == len(expected) > 0, "invalid lock")
    checked = []
    for lock in expected:
        actual = index.get(lock["path"])
        require(actual is not None and actual["bytes"] == lock["bytes"], "missing/size-changed file: " + lock["path"])
        methods = []
        for k in ("md5","sha256"):
            if k not in lock:
                continue
            value = actual.get(k)
            # Some Drive rclone versions expose MD5 but no SHA256. Always verify
            # mandatory MD5 when locked; SHA256 only when actually available.
            if k == "sha256" and not value:
                continue
            require(value and value.lower() == lock[k].lower(), "provider hash mismatch: " + lock["path"])
            methods.append(k)
        checked.append({"path":lock["path"],"bytes":lock["bytes"],"provider_hashes_verified":methods})
    return checked

def drive_probe(reg, dataset):
    if dataset=="fpv2":
        s=pinned_document(reg,"fp_inventory")
        directory=s["source"]["dataset_directory"]; remote=s["source"]["remote"]
        expected=[{k:x[k] for k in ("path","bytes","md5","sha256")} for x in s["archives"]]
    elif dataset=="mag4d":
        inv=pinned_document(reg,"mag_inventory"); library=pinned_document(reg,"mag_library_lock")
        expansion=pinned_document(reg,"mag_expansion_lock"); maps=pinned_document(reg,"mag_map_lock")
        directory=library["source"]["dataset_directory"]; remote=library["source"]["remote"]
        expected=[{"path":f"bags/{s['sequence']}/{x['name']}","bytes":x["bytes"]} for s in inv["sequences"] for x in s["files"]]
        bypath={x["path"]:x for x in expected}
        for x in library["files"]+[x for v in expansion["sequences"].values() for x in v]+maps["files"]:
            if x["path"] in bypath:
                require(bypath[x["path"]]["bytes"] == x["bytes"], "inconsistent historical lock")
            bypath[x["path"]]=x
        expected=list(bypath.values())
    else:
        raise ValueError("unsupported drive dataset")
    # Reuse the existing scoped Google Drive configuration parser; never echo config.
    parse=runpy.run_path(str(ROOT/"v2/data/plugins/gdrive.py"))["config"]
    secret=os.environ.pop("RCLONE_CONFIG_TEXT","")
    require(bool(secret),"missing rclone secret for scoped read")
    config=parse(secret,remote); del secret
    rows=[]
    with tempfile.TemporaryDirectory() as td:
        conf=Path(td)/"rclone.conf"
        conf.touch(mode=0o600); conf.write_text(config); del config
        env={k:v for k,v in os.environ.items() if k not in {"RCLONE_CONFIG_TEXT","KAGGLE_USERNAME","KAGGLE_KEY"}}
        for sub in sorted({x["path"].split("/")[0] for x in expected}):
            require(sub in {"sensor_data","bags","poses","maps","summary"},"unexpected directory scope")
            proc=subprocess.run(["rclone","--config",str(conf),"--log-level","ERROR",
                                 "lsjson",f"{remote}:{directory}/{sub}","--recursive","--files-only","--hash"],
                                capture_output=True,timeout=240,env=env)
            require(proc.returncode==0,"scoped rclone metadata listing failed: "+sub)
            for item in json.loads(proc.stdout):
                hs={k.lower():v for k,v in (item.get("Hashes") or {}).items()}
                rows.append({"path":sub+"/"+item["Path"],"bytes":item["Size"],
                             "md5":hs.get("md5"),"sha256":hs.get("sha256")})
    return {"dataset":dataset,"metadata_only":True,"payload_verified":False,
            "checked":metadata_check(expected,rows),"promotion":False}

def legacy_probe(dataset, checkout, out):
    require(dataset in {"rtk-slam","msn-de","i2nav-robot"},"unknown legacy provider")
    legacy=read(ROOT/"datasets/registry.json")
    d=next(x for x in legacy["datasets"] if x["id"]==dataset)
    require(checkout and subprocess.check_output(["git","rev-parse","HEAD"],cwd=checkout,text=True).strip()==d["snapshot"],"legacy checkout mismatch")
    env=dict(os.environ)
    if dataset!="msn-de":
        env.pop("KAGGLE_USERNAME",None);env.pop("KAGGLE_KEY",None)
    if dataset!="i2nav-robot":env.pop("RCLONE_CONFIG_TEXT",None)
    with tempfile.TemporaryDirectory() as td:
        temp=Path(td)/"source.json"
        p=subprocess.run([os.sys.executable,str(ROOT/"datasets/source_preflight.py"),dataset,str(checkout),str(temp)],
                         env=env,capture_output=True,timeout=720)
        require(p.returncode==0,"legacy source probe failed; historical lock retained")
        data=read(temp)
        if dataset=="msn-de":
            old=read(ROOT/"datasets/evidence/2026-12-19/msn-inventory/volume_manifest.json")
            key=lambda x:(x["slug"],x["name"],x["totalBytes"])
            require(sorted(map(key,old))==sorted(map(key,data)),"Kaggle volume identity changed")
        result={"dataset":dataset,"metadata_only":True,"payload_verified":False,
                "source_receipt_sha256":hashlib.sha256(temp.read_bytes()).hexdigest(),
                "evidence":data,"promotion":False}
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--dataset",choices=["rtk-slam","msn-de","i2nav-robot","fpv2","mag4d"],required=True)
    p.add_argument("--checkout",type=Path)
    p.add_argument("--out",type=Path,required=True)
    a=p.parse_args()
    reg=read(CATALOG);validate(reg,read(LEGACY))
    result=drive_probe(reg,a.dataset) if a.dataset in {"fpv2","mag4d"} else legacy_probe(a.dataset,a.checkout,a.out)
    a.out.parent.mkdir(parents=True,exist_ok=True)
    a.out.write_text(json.dumps(result,indent=2)+"\n")
    print(a.dataset,"metadata gate passed; not payload or accuracy qualification")
if __name__=="__main__":
    try:main()
    except (ValueError, KeyError, OSError, subprocess.SubprocessError) as e:
        # No captured subprocess stderr/stdout or OAuth contents.
        raise SystemExit(str(e) if isinstance(e,ValueError) else "source probe failed")
