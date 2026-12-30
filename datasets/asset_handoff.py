"""Scoped, hash-locked map/query diagnostic handoff. No solver or promotion."""
import argparse,hashlib,json,os,re,subprocess,sys,tempfile,zipfile
from pathlib import Path
from datasets.asset_contract import validate,verify_payload
from datasets.cli import ROOT,read,require

LOCK=ROOT/"datasets/preparation/asset-lock.json"
def digest(data):return hashlib.sha256(data).hexdigest()
def open_locked(root,entry):
    p=root/(str(entry["id"])+".zip")
    if not p.exists():
        require(bool(os.environ.get("GH_TOKEN")),"missing read-only artifact token")
        repo=os.environ["GITHUB_REPOSITORY"]
        url=f"https://api.github.com/repos/{repo}/actions/artifacts/{entry['id']}/zip"
        subprocess.run(["curl","-fsSL","--max-time","180","-H","@-","-o",str(p),url],
            input="Authorization: Bearer "+os.environ["GH_TOKEN"]+"\n",text=True,check=True)
    require(digest(p.read_bytes())==entry["sha256"],"artifact ZIP hash mismatch")
    z=zipfile.ZipFile(p)
    require(len(z.namelist())==len(set(z.namelist())) and sum(x.file_size for x in z.infolist())<200*1024**2,"unsafe artifact contents")
    return z

def build(mode,cache,private,public):
    spec=read(LOCK)["assets"][mode]; private.mkdir(mode=0o700);public.mkdir()
    def asset(role,name,data,expected=None):
        h=digest(data);require(expected is None or h==expected,"member SHA mismatch")
        access="consumer" if role in {"map","query","calibration"} else "evaluator"
        root=public if access=="consumer" else private
        p=root/role/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(data)
        return dict(role=role,path=role+"/"+name,sha256=h,bytes=len(data),access=access)
    items=[]
    with open_locked(cache,spec["geometry"]) as geo,open_locked(cache,spec["reference"]) as ref:
        if mode=="d07":
            ci=geo.read("index.json");ri=ref.read("index.json");c=json.loads(ci);r=json.loads(ri)
            require(c["dataset"]==r["dataset"]=="D07" and r["consumer_index_sha256"]==digest(ci),"D07 geometry/evaluator mismatch")
            require(c["diagnostic_only"] is True and r["diagnostic_only"] is True and c["promotion"] is False and r["promotion"] is False and r["formal_accuracy"] is False and r["pose_frame_verified"] is False,"D07 qualification changed")
            require(c["map"]=="map.pcd" and c["query_count"]==32 and len(c["queries"])==32,"D07 query scope")
            ids={q["query_id"] for q in c["queries"]}
            require(len(ids)==32 and ids=={q["query_id"] for q in r["reference"]},"D07 query ID mismatch")
            require(set(geo.namelist())=={"index.json","map.pcd"}|{"queries/"+i+".pcd" for i in ids} and set(ref.namelist())=={"index.json"},"D07 extra members")
            items.append(asset("map","map.pcd",geo.read("map.pcd"),c["map_sha256"]))
            for q in c["queries"]:
                i=q["query_id"]; require(re.fullmatch("[0-9a-f]{24}",i) and q["file"]=="queries/"+i+".pcd","invalid opaque query")
                items.append(asset("query",i+".pcd",geo.read(q["file"]),q["sha256"]))
            items.append(asset("reference","index.json",ri))
            with open_locked(cache,spec["association"]) as assoc:
                require(set(assoc.namelist())=={"qualification.json","association.csv"},"unexpected association members")
                q=assoc.read("qualification.json");a=json.loads(q)
                require(a["consumer_index_sha256"]==digest(ci) and a["evaluator_index_sha256"]==digest(ri) and a["matched"]==8221 and a["registration_ready"] is False,"D07 association mismatch")
                items.append(asset("association","association.csv",assoc.read("association.csv"),a["association_csv_sha256"]))
                items.append(asset("association","qualification.json",q))
            n=32;labels=32;scope="frozen sampled geometry and evaluator hypotheses; not full raw query or verified frame"
        else:
            c=json.loads(geo.read("manifest.json"));r=json.loads(ref.read("query-reference.json"))
            require(set(c)=={"mode","scope","map_points","map_sha256","queries"} and c["mode"]==r["mode"]==mode and r["scope"]=="evaluator_only","GLoc scope mismatch")
            ids={q["id"] for q in c["queries"]};require(ids=={f"q{i:04d}" for i in range(24)} and len(c["queries"])==24 and len(r["queries"])==24,"GLoc denominator mismatch")
            refs={q["id"]:q for q in r["queries"]};require(set(refs)==ids,"reference ID mismatch")
            require(set(geo.namelist())=={"manifest.json","map.npy"}|{i+".npy" for i in ids},"extra consumer members")
            allowed={"query-reference.json"}|({"frame_consistency_diagnostic.json"} if mode=="jeplo" else set())
            require(set(ref.namelist())==allowed,"extra evaluator members")
            items.append(asset("map","map.npy",geo.read("map.npy"),c["map_sha256"]))
            for q in c["queries"]:
                require(set(q)=={"id","points","sha256"} and q["points"]==refs[q["id"]]["points"],"GLoc query metadata mismatch")
                items.append(asset("query",q["id"]+".npy",geo.read(q["id"]+".npy"),q["sha256"]))
            for name in sorted(allowed):items.append(asset("reference",name,ref.read(name)))
            n=24;labels=sum(q["gt_associated"] is True for q in refs.values());scope="frozen single-scan geometry; registration-derived or unverified frame, no formal accuracy"
    m=dict(schema_version=1,dataset=spec["dataset"],query_session=spec["query_session"],map_session=spec["map_session"],frame_status="unverified",independence="unverified",assets=items,promotion=False)
    v=validate(m);verify_payload(public,v["consumer"]);verify_payload(private,v["evaluator"])
    public_manifest={"dataset":m["dataset"],"query_session":m["query_session"],"map_session":m["map_session"],"assets":v["consumer"],"execution_authorized":False}
    (public/"input-manifest.json").write_text(json.dumps(public_manifest,indent=2)+"\n")
    for p in public.rglob("*"):p.chmod(0o555 if p.is_dir() else 0o444)
    public.chmod(0o555)
    return m,dict(mode=mode,query_count=n,labeled_or_hypothesis_count=labels,scope=scope,registration_ready=False,promotion=False)
def prove(private,public,m):
    require(os.geteuid()==0,"unprivileged boundary proof requires root controller")
    def check(*args):subprocess.run(["runuser","-u","dataset-consumer","--","env","-i","PATH=/usr/bin:/bin",*map(str,args)],cwd=public,check=True)
    check("test","!","-x",private);check("test","!","-w",public)
    for a in m["assets"]:
        p=(public if a["access"]=="consumer" else private)/a["path"]
        if a["access"]=="consumer":check("test","-r",p);check("test","!","-w",p);check("test","!","-w",p.parent)
        else:check("test","!","-r",p)
    check("test","!","-w",public/"input-manifest.json")
    check(sys.executable,"-c","import hashlib,json,pathlib; m=json.load(open('input-manifest.json')); assert all(hashlib.file_digest(pathlib.Path(a['path']).open('rb'),'sha256').hexdigest()==a['sha256'] for a in m['assets'])")
def main():
    p=argparse.ArgumentParser();p.add_argument("mode",choices=read(LOCK)["assets"]);p.add_argument("--out",type=Path,required=True);a=p.parse_args()
    with tempfile.TemporaryDirectory(prefix="ds5-assets-") as td:
        root=Path(td);root.chmod(0o711);cache=root/"zip";cache.mkdir(mode=0o700);private=root/"private";public=root/"public"
        m,r=build(a.mode,cache,private,public);prove(private,public,m)
        r.update(artifact_hashes_verified=True,unprivileged_readback=True,reference_excluded=True,manifest=m,algorithm_execution=False)
        a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(r,indent=2)+"\n")
if __name__=="__main__":main()
