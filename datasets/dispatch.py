"""Produce bounded matrix inputs for a committed, reviewed DS8 execution request.

No generic execution, candidate promotion, dynamic code path or arbitrary job
dispatch. Each matrix row selects a previously reviewed adapter from an archive.
"""
import argparse
import hashlib
import json
import os
import re
from pathlib import Path
from datasets.cli import ROOT, CATALOG, LEGACY, read, require, validate, lookup
from datasets.preparation_ds7 import verify
from datasets.benchmark import ASSETS

REQUEST=ROOT/"datasets/requests/DS-8-dispatch.json"
ADAPTERS={"runtime_native","runtime_extension"}


def make_plan(request, registry, legacy, evidence, request_hash):
    validate(registry, legacy)
    require(isinstance(request,dict) and set(request)=={"schema_version","experiment_id","cases"}
            and type(request["schema_version"]) is int and request["schema_version"]==1
            and isinstance(request["experiment_id"],str) and re.fullmatch(r"DS-8-[A-Za-z0-9_-]+",request["experiment_id"])
            and isinstance(request["cases"],list) and 1<=len(request["cases"])<=9,"invalid DS8 reviewed request")
    require(re.fullmatch("[0-9a-f]{64}",request_hash) and evidence["promotion"] is False
            and evidence["generic_execution"] is False,"unsafe dispatch evidence")
    native,geometry,seen=[],[],set()
    for item in request["cases"]:
        require(isinstance(item,dict),"invalid case type")
        op=item.get("operation")
        require(op in ("frozen_native_replay","geometry_smoke") and
                set(item)=={"operation","track","dataset","sequence", "profile" if op=="frozen_native_replay" else "map_session"},
                "unsupported or unsafe dispatch operation/schema")
        d,s=lookup(registry,item["dataset"],item["sequence"]);k=(d["id"],s["id"])
        key=(op,*k)
        require(key not in seen,"duplicate canonical dispatch case");seen.add(key)
        if op=="frozen_native_replay":
            require(item["track"]=="lio_gnss_hf" and s["tracks"].get("lio_gnss_hf",{}).get("status")=="frozen_reproduced_strict"
                    and s["bundle_route"]=="v2_data_legacy","not a reviewed native legacy route")
            rows=[r for r in evidence["native"] if (r["dataset"],r["sequence"])==k]
            require(len(rows)==1,"no verified native replay receipt")
            r=rows[0]
            require(r["status"]=="verified_frozen_replay" and r["replay_pass"] is True
                    and r["runtime_admission"] is False and r["adapter"] in ADAPTERS
                    and item["profile"]==r["profile"],"native route/profile not verified")
            c=r["case"]
            require(set(c)=={"dataset","sequence","id","key","snapshot","kind","hz","transport"}
                    and (c["dataset"],c["sequence"])==k and c["key"]==r["contract_key"]
                    and c["snapshot"]==r["algorithm_revision"] and c["kind"] in ("native","run13")
                    and c["transport"] in ("native-10hz","native-1hz"),"invalid native adapter identity")
            native.append(dict(c,adapter=r["adapter"]))
        else:
            require(k in ASSETS,"no reviewed sampled geometry route")
            track,mode,map_session=ASSETS[k]
            require(item["track"]==track and item["map_session"]==map_session,"geometry pair/track not reviewed")
            rows=[r for r in evidence["geometry"] if (r["dataset"],r["sequence"])==k]
            require(len(rows)==1,"no verified geometry receipt")
            r=rows[0]
            require(r["status"]=="verified_geometry_consumer" and r["runtime_admission"] is False
                    and r["mode"]==mode and r["map_session"]==map_session,"geometry receipt scope mismatch")
            geometry.append(dict(dataset=k[0],sequence=k[1],map_session=map_session,mode=mode))

    return dict(schema_version=1,experiment_id=request["experiment_id"],request_sha256=request_hash,
                reviewed_scope=True,execution_authorized=False,generic_execution=False,promotion=False,
                native_matrix={"include":native},geometry_matrix={"include":geometry},
                native_count=len(native),geometry_count=len(geometry),
                scope="Explicit reviewed routes only. Offline plan does not launch jobs; committed workflow request selects matrix jobs.")


def main():
    p=argparse.ArgumentParser(description=__doc__); sub=p.add_subparsers(dest="action",required=True)
    plan=sub.add_parser("plan");plan.add_argument("--request",type=Path,required=True)
    plan.add_argument("--out",type=Path,required=True);plan.add_argument("--github-output",action="store_true")
    a=p.parse_args()
    raw=a.request.read_bytes()
    if a.github_output:
        require(a.request.resolve()==REQUEST.resolve() and bool(os.environ.get("GITHUB_OUTPUT")),
                "CI matrix must come from committed reviewed request")
    result=make_plan(json.loads(raw),read(CATALOG),read(LEGACY),verify(),hashlib.sha256(raw).hexdigest())
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with a.out.open("x",encoding="utf-8") as f:f.write(json.dumps(result,indent=2)+"\n")
    if a.github_output:
        with open(os.environ["GITHUB_OUTPUT"],"a") as f:
            for name in ("native_matrix","geometry_matrix","native_count","geometry_count"):
                f.write(name+"="+json.dumps(result[name],separators=(",",":"))+"\n")
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,TypeError,OSError) as e:raise SystemExit(str(e))
