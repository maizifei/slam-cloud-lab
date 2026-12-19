#!/usr/bin/env python3
"""Read-only OneDrive provider probe; never publish credentials or downloaded content."""
import argparse, hashlib, json, os, pathlib, re, subprocess, tempfile

def main():
    p=argparse.ArgumentParser()
    p.add_argument("provider",type=pathlib.Path,help="JSON provider object or registry.json")
    p.add_argument("--output",type=pathlib.Path,required=True)
    p.add_argument("--sample",help="explicit relative path of a small file to hash; never uploaded")
    p.add_argument("--max-bytes",type=int,default=16*1024*1024)
    a=p.parse_args()
    src=json.loads(a.provider.read_text())
    if "datasets" in src:
        src=next(d["source"] for d in src["datasets"] if d["id"]=="i2nav-robot")
    assert src["provider"]=="onedrive-rclone"
    remote=src["remote"]; drive=src["drive_id"]; root=src["root_folder_id"]
    assert re.fullmatch(r"[A-Za-z0-9_-]+",remote) and all(x and not any(c.isspace() for c in x) for x in (drive,root))
    cfg=os.environ.pop("RCLONE_CONFIG_TEXT",None)
    if not cfg: raise SystemExit("Missing RCLONE_CONFIG_TEXT (configure ONEDRIVE_RCLONE_CONFIG).")
    with tempfile.TemporaryDirectory() as tmp:
        config=pathlib.Path(tmp)/"rclone.conf";config.write_text(cfg);config.chmod(0o600)
        del cfg
        common=["rclone","--config",str(config),"--onedrive-drive-id",drive,"--onedrive-root-folder-id",root]
        def call(args):
            # Suppress remote errors that could include temporary signed URLs.
            q=subprocess.run(common+args,capture_output=True,check=False,timeout=900)
            if q.returncode: raise SystemExit(f"rclone {args[0]} failed (code {q.returncode}); inspect auth/connectivity locally")
            return q.stdout
        rows=json.loads(call(["lsjson",remote+":","--recursive","--files-only"]))
        entries=sorted([{"path":r["Path"],"bytes":r["Size"],"id":r.get("ID"),"modified":r.get("ModTime")} for r in rows],key=lambda r:r["path"])
        if not entries: raise SystemExit("Empty remote listing")
        result={"provider":"onedrive-rclone","drive_id":drive,"root_folder_id":root,"files":entries,
                "manifest_sha256":hashlib.sha256(json.dumps(entries,sort_keys=True,separators=(",",":")).encode()).hexdigest()}
        if a.sample:
            path=pathlib.PurePosixPath(a.sample)
            assert not path.is_absolute() and ".." not in path.parts and path.as_posix()==a.sample
            row=next(x for x in entries if x["path"]==a.sample)
            assert 0<=row["bytes"]<=a.max_bytes
            dest=pathlib.Path(tmp)/"sample"
            call(["copyto",remote+":"+a.sample,str(dest),"--max-size",str(a.max_bytes)])
            assert dest.stat().st_size==row["bytes"]
            with dest.open("rb") as stream: digest=hashlib.file_digest(stream,"sha256").hexdigest()
            result["download_test"]={"path":a.sample,"bytes":row["bytes"],"sha256":digest}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,indent=2)+"\n")
    print(f"Listed {len(entries)} files; sample checked: {bool(a.sample)}")
if __name__=="__main__":main()
