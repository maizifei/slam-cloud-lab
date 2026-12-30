"""Read-only dataset catalog. Never downloads or dispatches an experiment."""
import argparse
import json
import re
import subprocess
from pathlib import Path, PurePosixPath

ROOT = Path(__file__).resolve().parents[1]
CATALOG = ROOT / "datasets/catalog/registry.json"
LEGACY = ROOT / "v2/data/catalog.json"
DOCUMENT = ROOT / "datasets/CATALOG.md"
STAGES = {"discovered", "inventoried", "historically_replayed", "diagnostic_replayed"}
STATES = {"historical_result", "frozen_reproduced_strict", "frozen_reproduced_diagnostic",
          "diagnostic_only", "branch_execution_diagnostic"}
TRACKS = {"lio", "livo", "lio_gnss_hf", "online_map", "lio_map_hf",
          "lio_map_gnss_hf", "global_relocalization", "robustness"}
REFERENCES = {"sparse_control_points", "conditional_position", "dense_local_independence_unverified",
              "reference_frame_unverified", "registration_derived"}
PROVIDERS = {"huggingface", "kaggle", "onedrive-rclone", "gdrive-rclone", "zenodo", "unresolved"}
HEX = re.compile(r"^[0-9a-f]{40}$")
KEY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")

def require(condition, message):
    if not condition:
        raise ValueError(message)

def read(path):
    return json.loads(path.read_text(encoding="utf-8"))

def validate(registry, legacy):
    require(registry["schema_version"] == 1, "unsupported schema")
    require(registry["policy"] == {"generic_execution": False, "automatic_promotion": False,
                                    "reference_evaluator_only": True}, "unsafe policy")
    refs = registry["provenance"]
    def evidence(ids):
        require(isinstance(ids, list) and bool(ids) and len(ids) == len(set(ids)), "missing/duplicate evidence")
        require(all(x in refs for x in ids), "unknown evidence")
    for key, p in refs.items():
        require(KEY.fullmatch(key) and HEX.fullmatch(p["commit"]) and HEX.fullmatch(p["blob_sha"]), "invalid provenance identity")
        path = PurePosixPath(p["path"])
        require(not path.is_absolute() and ".." not in path.parts and str(path) == p["path"], "unsafe provenance path")
        require(p["review"] in ("contents_reviewed", "path_inventory_only"), "invalid review status")
    ids = set()
    for d in registry["datasets"]:
        require(KEY.fullmatch(d["id"]) and d["id"] not in ids, "duplicate/invalid dataset")
        ids.add(d["id"])
        require(d["provider"] in PROVIDERS, "unknown provider")
        require(d["source"]["lock"] in refs, "missing source lock")
        require(d["source"]["url"].startswith("https://"), "non-HTTPS source")
        require(all(re.fullmatch(r"[A-Z][A-Z0-9_]*", x) for x in d["source"]["secret_names"]), "invalid secret name")
        evidence(d["evidence"])
        names = set()
        for s in d["sequences"]:
            require(s["stage"] in STAGES, "invalid stage")
            for n in [s["id"], *s["aliases"]]:
                require(KEY.fullmatch(n) and n not in names, "duplicate/invalid sequence or alias: " + n)
                names.add(n)
            evidence(s["evidence"])
            for t, q in s["tracks"].items():
                require(t in TRACKS and q["status"] in STATES and q["reference"] in REFERENCES, "invalid track")
                evidence(q["evidence"])
                require(bool(q["notes"]), "missing track limitations")
                require(s["stage"] in {"historically_replayed", "diagnostic_replayed"}, "inventory-only track result")
            if s["bundle_route"] is not None:
                require(s["bundle_route"] == "v2_data_legacy" and
                        s["id"] in legacy["datasets"].get(d["id"], {}).get("sequences", {}), "unverified legacy route")
    return {"datasets": len(ids), "sequences": sum(len(d["sequences"]) for d in registry["datasets"]), "provenance": len(refs)}

def lookup(registry, dataset, sequence):
    d = next((d for d in registry["datasets"] if d["id"] == dataset), None)
    require(d is not None, "unknown dataset")
    s = next((s for s in d["sequences"] if sequence in [s["id"], *s["aliases"]]), None)
    require(s is not None, "unknown sequence")
    return d, s

def select(registry, track, strict_only=False):
    return [{"dataset": d["id"], "sequence": s["id"], **s["tracks"][track]}
            for d in registry["datasets"] for s in d["sequences"]
            if track in s["tracks"] and (not strict_only or s["tracks"][track]["status"] == "frozen_reproduced_strict")]

def resolve(registry, dataset, sequence, track=None, legacy_bundle=False):
    d, s = lookup(registry, dataset, sequence)
    if track:
        require(track in s["tracks"], "no evidence for requested track")
    if legacy_bundle:
        require(s["bundle_route"] == "v2_data_legacy", "no existing v2 data bundle recipe; fail closed")
    return {"dataset": d["id"], "sequence": s["id"], "source": d["source"],
            "track": s["tracks"].get(track), "bundle_route": s["bundle_route"],
            "generic_execution": False, "reference_evaluator_only": True,
            "legacy_cli": "v2/data/cli.py" if s["bundle_route"] else None,
            "provenance": {k: registry["provenance"][k] for k in sorted(set(d["evidence"] + s["evidence"] + (s["tracks"][track]["evidence"] if track else [])))},
            "notes": "Metadata resolution only; use existing pinned recipe in its isolated workspace. No authorization to run new benchmark."}

def markdown(registry):
    out = ["# Dataset catalog / 数据集目录", "", "Generated by `python -m datasets.cli render`. Do not edit manually.", "",
           "Status is scoped to historical evidence. Strict reproduction is not formal independent accuracy or generic execution admission.",
           "Unknown/absent track = no verified result indexed; not necessarily unavailable.", "",
           "| Dataset | Provider | Sequences | Historical/diagnostic cases | Existing v2 bundle routes |",
           "|---|---|---:|---:|---:|"]
    for d in registry["datasets"]:
        ss = d["sequences"]
        out.append(f"| {d['id']} | {d['provider']} | {len(ss)} | {sum(bool(s['tracks']) for s in ss)} | {sum(bool(s['bundle_route']) for s in ss)} |")
    for d in registry["datasets"]:
        out.extend(["", f"## {d['id']} — {d['name']}", "", d["notes"], "",
                    "| Sequence | Aliases | Stage | Track evidence status | Existing bundle |",
                    "|---|---|---|---|---|"])
        for s in d["sequences"]:
            states = "; ".join(f"{k}: {v['status']}" for k, v in sorted(s["tracks"].items())) or "—"
            out.append(f"| {s['id']} | {', '.join(s['aliases']) or '—'} | {s['stage']} | {states} | {s['bundle_route'] or '—'} |")
        out.extend(["", "Evidence: " + ", ".join(f"[{k}](https://github.com/maizifei/slam-cloud-lab/blob/{registry['provenance'][k]['commit']}/{registry['provenance'][k]['path']})"
                                                  for k in d["evidence"]) + "."])
    return "\n".join(out) + "\n"

def verify_git(registry, commit):
    refs = [p for p in registry["provenance"].values() if p["commit"] == commit]
    require(refs, "unknown evidence commit")
    for p in refs:
        actual = subprocess.check_output(["git", "rev-parse", f"{commit}:{p['path']}"], cwd=ROOT, text=True).strip()
        require(actual == p["blob_sha"], "provenance blob changed: " + p["path"])
    return {"commit": commit, "verified": len(refs)}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    actions = p.add_subparsers(dest="action", required=True)
    actions.add_parser("list")
    i = actions.add_parser("inspect"); i.add_argument("dataset")
    s = actions.add_parser("select"); s.add_argument("--track", choices=sorted(TRACKS), required=True); s.add_argument("--strict-frozen-only", action="store_true")
    r = actions.add_parser("resolve"); r.add_argument("--dataset", required=True); r.add_argument("--sequence", required=True); r.add_argument("--track", choices=sorted(TRACKS)); r.add_argument("--legacy-bundle", action="store_true")
    v = actions.add_parser("validate"); v.add_argument("--check-doc", action="store_true"); v.add_argument("--dataset")
    g = actions.add_parser("verify-provenance"); g.add_argument("--commit", required=True)
    actions.add_parser("render")
    a = p.parse_args()
    reg = read(CATALOG); legacy = read(LEGACY); stats = validate(reg, legacy)
    if a.action == "list":
        result = [{k:d[k] for k in ("id","name","provider")} | {"sequences":len(d["sequences"])} for d in reg["datasets"]]
    elif a.action == "inspect":
        result = next((d for d in reg["datasets"] if d["id"] == a.dataset), None); require(result is not None, "unknown dataset")
    elif a.action == "select":
        result = select(reg, a.track, a.strict_frozen_only)
    elif a.action == "resolve":
        result = resolve(reg, a.dataset, a.sequence, a.track, a.legacy_bundle)
    elif a.action == "validate":
        if a.check_doc:
            require(DOCUMENT.read_text(encoding="utf-8") == markdown(reg), "CATALOG.md stale; run render")
        if a.dataset:
            d = next((d for d in reg["datasets"] if d["id"] == a.dataset), None)
            require(d is not None, "unknown dataset"); stats = {"dataset": d["id"], "sequences": len(d["sequences"])}
        result = stats | {"valid":True, "generic_execution":False}
    elif a.action == "verify-provenance":
        result = verify_git(reg, a.commit)
    else:
        DOCUMENT.write_text(markdown(reg),encoding="utf-8"); result={"generated":str(DOCUMENT.relative_to(ROOT))}
    print(json.dumps(result, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error))
