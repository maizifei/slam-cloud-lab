"""Bridge unified IDs to the existing immutable v2 data recipe; explicit planning only."""
import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from datasets.cli import ROOT, CATALOG, LEGACY, read, validate, lookup, require

def prepare_plan(request, registry, legacy):
    validate(registry,legacy)
    require(set(request)=={"experiment_id","cases"} and re.fullmatch(r"DS-[A-Za-z0-9_-]+",request["experiment_id"]), "invalid request")
    seen=set(); cases=[]
    require(request["cases"],"empty request")
    for item in request["cases"]:
        require(set(item)=={"dataset","sequence","mode"},"invalid case")
        d,s=lookup(registry,item["dataset"],item["sequence"])
        require(s["bundle_route"]=="v2_data_legacy","no existing bundle route")
        require(item["mode"] in {"cold","recover"},"unsupported mode")
        require(item["mode"]!="recover" or d["id"]=="i2nav-robot","recovery only qualified for existing OneDrive recipe")
        key=(d["id"],s["id"])
        require(key not in seen,"duplicate resolved case");seen.add(key)
        cases.append({"dataset":key[0],"sequence":key[1],"mode":item["mode"]})
    # Legacy planner retains its exact contract-key calculation. Do not reimplement it.
    legacy_request={"experiment_id":"V2-P1-06-"+request["experiment_id"],"cases":cases}
    with tempfile.TemporaryDirectory() as td:
        temp=Path(td); f=temp/"request.json";f.write_text(json.dumps(legacy_request))
        env=__import__("os").environ.copy();env.pop("GITHUB_OUTPUT",None)
        run=subprocess.run([sys.executable,str(ROOT/"v2/data/cli.py"),"plan","--request",str(f),"--evidence",str(temp)],
                           cwd=ROOT,env=env,check=True,capture_output=True,text=True)
        plan=read(temp/"resolved-plan.json")
    return {"experiment_id":request["experiment_id"],"legacy_request":legacy_request,
            "legacy_plan":plan,"execution_authorized":False,
            "reference_evaluator_only":True,"promotion":False}

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--request",type=Path,required=True);p.add_argument("--out",type=Path,required=True)
    a=p.parse_args(); result=prepare_plan(read(a.request),read(CATALOG),read(LEGACY))
    require(not a.out.exists(),"refusing to overwrite plan")
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps({"cases":len(result["legacy_plan"]["cases"]),"execution_authorized":False}))
if __name__=="__main__":
    try:main()
    except (ValueError,KeyError,OSError,subprocess.SubprocessError) as e:raise SystemExit(str(e))
