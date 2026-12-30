"""Explicit DS-4-E preparation expansion and DS-5-A isolated consumer handoff.
Uses frozen native CAS; no estimator execution or generic admission.
"""
import argparse, json, os, subprocess, sys
from pathlib import Path
from datasets.cli import ROOT,CATALOG,LEGACY,read,require
from datasets.route import prepare_plan

REQUEST=ROOT/"datasets/requests/DS-4-E.json"
EXPECTED=[("rtk-slam","construction_seq1","cold"),("rtk-slam","stadtgarten_seq1","cold"),("msn-de","06_1128_outdoor_campus","cold")]
def plan():
    result=prepare_plan(read(REQUEST),read(CATALOG),read(LEGACY))
    cases=result["legacy_plan"]["cases"]
    require(result["experiment_id"]=="DS-4-E" and [(c["dataset"],c["sequence"],c["mode"]) for c in cases]==EXPECTED,"unreviewed DS-4-E scope")
    return result

def handoff(dataset,sequence,key,private,view,evidence,user):
    cases=plan()["legacy_plan"]["cases"]
    require(any((x["dataset"],x["sequence"],x["key"])==(dataset,sequence,key) for x in cases),"unreviewed case/key")
    require(os.geteuid()==0 and user=="dataset-consumer","requires dedicated unprivileged consumer")
    private=private.resolve();view=view.resolve();evidence=evidence.resolve()
    require(private==ROOT/"legacy" and view.parent==ROOT and not view.exists() and not evidence.is_relative_to(private),"unsafe workspace")
    sys.path.insert(0,str(ROOT/"v2/runner"))
    import native
    spec=native.case(dataset,sequence)
    require(spec["contract_key"]==key,"contract changed")
    private.chmod(0o700)
    store=private/"consumer-store"
    manifest=native.publish(spec,private/"bundle",store)
    public=native.restore(spec,store,view)
    require(native.check_input(view)==public,"consumer readback mismatch")
    require(not any(k.startswith("reference/") for k in public["files"]),"truth in consumer manifest")
    def as_user(*cmd):
        subprocess.run(["runuser","-u",user,"--","env","-i","PATH=/usr/bin:/bin",*map(str,cmd)],check=True,cwd=view)
    as_user("test","!","-x",private)
    as_user("test","!","-x",store)
    for k in manifest["files"]:
        if k.startswith("reference/"):as_user("test","!","-r",store/key/k)
    as_user("test","!","-w",view)
    as_user("test","!","-w",view/"sensors")
    for k in [*public["files"],"input-manifest.json"]:
        as_user("test","-r",view/k);as_user("test","!","-w",view/k)
    # Real unprivileged byte verification, using the read-only view and no source credentials.
    as_user(sys.executable,"-c","import json,hashlib,pathlib; p=pathlib.Path('.'); m=json.load(open('input-manifest.json')); assert all(hashlib.file_digest((p/k).open('rb'),'sha256').hexdigest()==v for k,v in m['files'].items())")
    require(native.check_input(view)==public,"consumer changed after probe")
    evidence.mkdir(parents=True,exist_ok=True)
    (evidence/"input-manifest.json").write_text(json.dumps(public,indent=2)+"\n")
    (evidence/"consumer-receipt.json").write_text(json.dumps(dict(dataset=dataset,sequence=sequence,contract_key=key,
        cold_publish=True,warm_restore=True,verified_payload=True,unprivileged_readback=True,reference_excluded=True,
        provider_called_on_restore=False,algorithm_build=False,algorithm_execution=False,promotion=False,storage_scope="runner-local"),indent=2)+"\n")
def main():
    p=argparse.ArgumentParser();p.add_argument("action",choices=("plan","handoff"));p.add_argument("--out",type=Path,required=True)
    p.add_argument("--dataset");p.add_argument("--sequence");p.add_argument("--key");p.add_argument("--private",type=Path);p.add_argument("--view",type=Path)
    a=p.parse_args()
    if a.action=="plan":
        r=plan();a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(r,indent=2)+"\n")
        if "GITHUB_OUTPUT" in os.environ:
            with open(os.environ["GITHUB_OUTPUT"],"a") as f:f.write("matrix="+json.dumps({"include":r["legacy_plan"]["cases"]},separators=(",",":"))+"\n")
    else:handoff(a.dataset,a.sequence,a.key,a.private,a.view,a.out,"dataset-consumer")
if __name__=="__main__":main()
