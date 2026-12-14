"""Public Kaggle file discovery with bounded single-file downloads; no full dataset zip."""
import os, json, re, shutil, hashlib, pathlib, sys, zipfile, subprocess
import requests
from urllib.parse import quote
ROOT=pathlib.Path(os.environ.get("EVIDENCE","evidence/run13a"))
ROOT.mkdir(parents=True,exist_ok=True)
DATA=pathlib.Path("msn_data"); DATA.mkdir(exist_ok=True)
SLUGS=["msn-de-open-sky","msn-de-campus","msn-de-campus-2","msn-de-campus-3","msn-de-transition","msn-de-indoor"]
BASE="https://www.kaggle.com/api/v1/datasets"
OWNER="lizhipro2025"
MAX=15*1024**3
RESERVE=12*1024**3
session=requests.Session()
# Public requests first; optional preconfigured repository secrets only if both supplied.
auth=(os.getenv("KAGGLE_USERNAME"),os.getenv("KAGGLE_KEY"))
if all(auth): session.auth=auth

def list_files(slug):
    rows=[]; token=None
    for page in range(100):
        resp=session.get(f"{BASE}/list/{OWNER}/{slug}",params={"pageToken":token} if token else {},timeout=60)
        if resp.status_code!=200: raise RuntimeError(f"HTTP {resp.status_code}")
        d=resp.json()
        if isinstance(d,list): return d
        chunk=d.get("datasetFiles",d.get("files",[]))
        if not isinstance(chunk,list): raise ValueError("unexpected listing schema")
        rows+=chunk
        token=d.get("nextPageToken")
        if not token: return rows
    raise RuntimeError("listing pagination exceeded")

def size(row):
    for key in ("totalBytes","size","sizeBytes","fileSize"):
        try: return int(row[key])
        except (KeyError,TypeError,ValueError): pass
    return None

def download(slug,row):
    name=row.get("name",row.get("fileName"))
    n=size(row)
    if not name or n is None or n<=0 or n>MAX or shutil.disk_usage(DATA).free<n+RESERVE: raise ValueError("unknown/unsafe size")
    dest=DATA/slug/name
    if not dest.resolve().is_relative_to(DATA.resolve()): raise ValueError("unsafe path")
    dest.parent.mkdir(parents=True,exist_ok=True)
    url=f"{BASE}/download/{OWNER}/{slug}/{quote(name,safe='')}"
    tmp=dest.with_suffix(dest.suffix+".part")
    h=hashlib.sha256(); count=0
    try:
        with session.get(url,params={"datasetVersionNumber":2} if slug=="msn-de-open-sky" else {},stream=True,timeout=(30,120)) as r:
            if r.status_code!=200: raise RuntimeError(f"HTTP {r.status_code}")
            with tmp.open("wb") as f:
                for b in r.iter_content(1024**2):
                    count+=len(b)
                    if count>MAX or shutil.disk_usage(DATA).free<RESERVE: raise RuntimeError("download disk guard")
                    f.write(b);h.update(b)
        if count<1: raise ValueError("empty response")
        tmp.rename(dest)
        wire_hash=h.hexdigest()
        if count!=n:
            # Kaggle may wrap an individual non-zip file in a single-member ZIP.
            if not zipfile.is_zipfile(dest): raise ValueError(f"byte mismatch {count} vs {n}")
            with zipfile.ZipFile(dest) as z:
                members=[i for i in z.infolist() if not i.is_dir()]
                if len(members)!=1 or pathlib.PurePosixPath(members[0].filename).name!=pathlib.Path(name).name or members[0].file_size!=n:
                    raise ValueError("unexpected single-file wrapper")
                with z.open(members[0]) as a,tmp.open("wb") as b:shutil.copyfileobj(a,b,1024**2)
            tmp.replace(dest)
        with dest.open("rb") as f: digest=hashlib.file_digest(f,"sha256").hexdigest()
        return {"path":str(dest),"bytes":dest.stat().st_size,"listed_bytes":n,"sha256":digest,"wire_sha256":wire_hash}
    finally:
        if tmp.exists():tmp.unlink()

def main():
    out={"sources":{},"downloads":[],"errors":[],"auth_configured":all(auth)}
    for slug in SLUGS:
        try:
            rows=list_files(slug);out["sources"][slug]=rows
        except Exception as e: out["errors"].append({"slug":slug,"phase":"list","error":type(e).__name__+": "+str(e)[:200]})
    (ROOT/"kaggle_manifest.json").write_text(json.dumps(out,indent=2))
    # Choose only first open-sky sequence and small metadata across categories.
    for slug,rows in out["sources"].items():
        for row in rows:
            name=row.get("name",row.get("fileName",""))
            n=size(row)
            if n and n<=20*1024**2 and re.search(r"\.(txt|csv|yaml|yml|json|pos|ubx|nmea|obs|nav|conf|ini|md|tum|gt)$",name,re.I):
                if len(out["downloads"])>=80: break
                try: out["downloads"].append(download(slug,row))
                except Exception as e: out["errors"].append({"file":name,"phase":"sidecar","error":type(e).__name__+": "+str(e)[:150]})
    rows=out["sources"].get(SLUGS[0],[])
    bags=[r for r in rows if re.search(r"\.(bag|zip|7z|tar\.gz)$",r.get("name",r.get("fileName","")),re.I) and size(r) and size(r)<=MAX]
    bags.sort(key=lambda r: (not bool(re.search(r"(open.?sky|sky)[_ -]?0?1",r.get("name",r.get("fileName","")),re.I)),size(r)))
    # Published archive is a split ZIP: author instructs rename z00 to .zip.
    # Only Open-sky is downloaded in this run, never the ~70 GB Campus category.
    split=[r for r in rows if re.fullmatch(r"open-sky\.z\d\d",r.get("name",r.get("fileName","")),re.I)]
    if split:
        split.sort(key=lambda r:r.get("name",r.get("fileName","")))
        names=[r.get("name",r.get("fileName","")) for r in split]
        expected=[f"open-sky.z{i:02d}" for i in range(5)]
        total=sum(size(r) or 0 for r in split)
        try:
            if names!=expected or total!=8794059151:raise ValueError("unexpected version-2 split manifest")
            if shutil.disk_usage(DATA).free<3*total+RESERVE:raise ValueError("insufficient split archive headroom")
            for row in split:
                out["downloads"].append(download(SLUGS[0],row))
                (ROOT/"kaggle_manifest.json").write_text(json.dumps(out,indent=2))
            folder=DATA/SLUGS[0]
            (folder/"open-sky.z00").rename(folder/"open-sky.zip")
            combined=folder/"open-sky-combined.zip"
            # Info-ZIP supports conversion from split archive to regular ZIP.
            subprocess.run(["zip","-s","0",str(folder/"open-sky.zip"),"--out",str(combined)],check=True)
            with zipfile.ZipFile(combined) as z:
                members=[{"name":i.filename,"compressed_bytes":i.compress_size,"bytes":i.file_size,"crc32":i.CRC} for i in z.infolist()]
            (ROOT/"split_archive_members.json").write_text(json.dumps(members,indent=2))
            out["split_archive"]={"status":"combined","source_total":total,"combined_bytes":combined.stat().st_size,"version":2}
            # Remove redundant downloaded parts only after successful full central-directory verification.
            (folder/"open-sky.zip").unlink()
            for name in names[1:]:(folder/name).unlink()
        except Exception as e:
            out["errors"].append({"phase":"split_zip","error":type(e).__name__+": "+str(e)[:200]})
            (ROOT/"kaggle_manifest.json").write_text(json.dumps(out,indent=2))
            raise
    elif bags:
        try:out["downloads"].append(download(SLUGS[0],bags[0]))
        except Exception as e:out["errors"].append({"phase":"bag","error":type(e).__name__+": "+str(e)[:150]})
    # No credentials needed for official public sample; use only if Kaggle couldn't fetch a bag.
    if not any(re.search(r"\.(bag|zip|7z|tar\.gz)$",x["path"],re.I) for x in out["downloads"]):
        out["errors"].append({"phase":"bag","error":"No eligible single Kaggle archive downloaded; official sample fallback handled by workflow."})
    (ROOT/"kaggle_manifest.json").write_text(json.dumps(out,indent=2))
    print("listed", {k:len(v) for k,v in out["sources"].items()}, "downloaded",len(out["downloads"]), "errors",len(out["errors"]))
if __name__=="__main__":main()
