"""Candidate map/query/reference manifest. No runtime admission or reference access for solvers."""
import hashlib, json, re
from pathlib import Path
from datasets.cli import require

ROLES={"map":"consumer","query":"consumer","calibration":"consumer","reference":"evaluator","association":"evaluator"}
def validate(manifest):
    require(set(manifest)=={"schema_version","dataset","query_session","map_session","frame_status","independence","assets","promotion"},"unexpected manifest field")
    require(manifest["schema_version"]==1 and manifest["promotion"] is False,"unsupported or promotion")
    require(manifest["frame_status"] in {"unverified","verified"} and manifest["independence"] in {"unverified","independent","correlated"},"unknown semantics")
    require(all(isinstance(manifest[k],str) and manifest[k] for k in ("dataset","query_session","map_session")),"identity missing")
    require(manifest["independence"]!="independent" or manifest["query_session"]!=manifest["map_session"],"same-session independence")
    paths=set(); roles=set()
    for asset in manifest["assets"]:
        require(set(asset)=={"role","path","sha256","bytes","access"},"invalid asset")
        role=asset["role"]; p=Path(asset["path"])
        require(role in ROLES and asset["access"]==ROLES[role],"role/access mismatch")
        require(not p.is_absolute() and ".." not in p.parts and p.as_posix()==asset["path"] and p.parts[0]==role and p.as_posix() not in paths,"unsafe or duplicate path")
        require(re.fullmatch("[0-9a-f]{64}",asset["sha256"]) and type(asset["bytes"]) is int and asset["bytes"]>0,"missing payload identity")
        paths.add(p.as_posix());roles.add(role)
    require({"map","query","reference"}<=roles,"missing required assets")
    return {"dataset":manifest["dataset"],"consumer":[a for a in manifest["assets"] if a["access"]=="consumer"],
            "evaluator":[a for a in manifest["assets"] if a["access"]=="evaluator"],"execution_authorized":False,"promotion":False}

def verify_payload(root, assets):
    for a in assets:
        p=root/a["path"]
        require(p.resolve().is_relative_to(root.resolve()) and p.is_file() and not p.is_symlink() and p.stat().st_size==a["bytes"],"payload missing or size mismatch")
        with p.open("rb") as f: require(hashlib.file_digest(f,"sha256").hexdigest()==a["sha256"],"payload hash mismatch")
