"""DS9: one reviewed request, three bounded executor matrices; no generic admission."""
import argparse, hashlib, json, os, re
from pathlib import Path
from datasets.cli import ROOT,CATALOG,LEGACY,read,require,validate,lookup
from datasets.dispatch import make_plan as base_plan
from datasets.preparation_ds8 import verify, PROFILE

REQUEST=ROOT/"datasets/requests/DS-9-dispatch.json"

def make_plan(request,registry,legacy,evidence,request_hash):
    validate(registry,legacy)
    require(isinstance(request,dict) and set(request)=={"schema_version","experiment_id","cases"} and type(request["schema_version"]) is int
            and request["schema_version"]==1 and re.fullmatch(r"DS-9-[A-Za-z0-9_-]+",request["experiment_id"])
            and isinstance(request["cases"],list) and 1<=len(request["cases"])<=10
            and re.fullmatch("[0-9a-f]{64}",request_hash) and evidence["promotion"] is False and evidence["generic_execution"] is False,"invalid reviewed DS9 request")
    legacy_cases=[];i2=[];seen=set()
    for item in request["cases"]:
        require(isinstance(item,dict),"invalid operation")
        if item.get("operation")!="i2nav_compat_replay":
            legacy_cases.append(item);continue
        require(set(item)=={"operation","dataset","sequence","track","profile"} and item["track"]=="lio_gnss_hf" and item["profile"]==PROFILE,"i2Nav profile/schema mismatch")
        d,s=lookup(registry,item["dataset"],item["sequence"]);k=(d["id"],s["id"])
        require(k==("i2nav-robot","building00") and s["bundle_route"]=="v2_data_legacy" and k not in seen,"unreviewed or duplicate i2Nav route");seen.add(k)
        rows=[x for x in evidence["native"] if (x["dataset"],x["sequence"])==k]
        require(len(rows)==1,"missing i2Nav compatibility evidence")
        r=rows[0];c=r["case"]
        require(r["status"]=="verified_compatibility_replay" and r["replay_pass"] is True and r["runtime_admission"] is False
                and r["adapter"]=="i2nav_compat" and r["profile"]==PROFILE and r["historical_stamp_parity_claimed"] is False
                and set(c)=={"dataset","sequence","key","snapshot","adapter","id","profile"} and (c["dataset"],c["sequence"])==k
                and c["profile"]==PROFILE and c["key"]==r["contract_key"] and c["snapshot"]==r["algorithm_revision"] and c["adapter"]=="i2nav_compat","i2Nav compatibility receipt mismatch")
        i2.append(c)
    if legacy_cases:
        old=dict(request,experiment_id="DS-8-DS9-Submatrix",cases=legacy_cases)
        p=base_plan(old,registry,legacy,{**evidence,"native":[r for r in evidence["native"] if r["adapter"]!="i2nav_compat"]},request_hash)
    else:p={"native_matrix":{"include":[]},"geometry_matrix":{"include":[]},"native_count":0,"geometry_count":0}
    return dict(schema_version=1,experiment_id=request["experiment_id"],request_sha256=request_hash,reviewed_scope=True,
                execution_authorized=False,generic_execution=False,promotion=False,native_matrix=p["native_matrix"],geometry_matrix=p["geometry_matrix"],
                i2nav_matrix={"include":i2},native_count=p["native_count"],geometry_count=p["geometry_count"],i2nav_count=len(i2),
                scope="Explicit reviewed routes only; i2Nav cold compatibility is distinct from historical B2 recovery. Offline plan does not launch jobs.")

def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest="action",required=True);q=sub.add_parser("plan");q.add_argument("--request",type=Path,required=True);q.add_argument("--out",type=Path,required=True);q.add_argument("--github-output",action="store_true")
    a=p.parse_args();raw=a.request.read_bytes()
    if a.github_output:require(a.request.resolve()==REQUEST.resolve() and bool(os.environ.get("GITHUB_OUTPUT")),"CI matrix must come from committed DS9 request")
    r=make_plan(json.loads(raw),read(CATALOG),read(LEGACY),verify(),hashlib.sha256(raw).hexdigest())
    a.out.parent.mkdir(parents=True,exist_ok=True)
    with a.out.open("x",encoding="utf-8") as f:f.write(json.dumps(r,indent=2)+"\n")
    if a.github_output:
        with open(os.environ["GITHUB_OUTPUT"],"a") as f:
            for k in ("native_matrix","geometry_matrix","i2nav_matrix","native_count","geometry_count","i2nav_count","request_sha256"):
                f.write(k+"="+(r[k] if k=="request_sha256" else json.dumps(r[k],separators=(",",":")))+"\n")
    print(json.dumps(r,indent=2))
if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,TypeError,OSError) as e:raise SystemExit(str(e))
