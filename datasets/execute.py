"""Explicit reviewed data-only execution gate; no generic authorization or promotion."""
import argparse
import json
import re
from pathlib import Path
from datasets.cli import ROOT, CATALOG, LEGACY, read, require
from datasets.route import prepare_plan

REQUEST = ROOT / "datasets/requests/DS-3-A.json"
TRANSLATED = ROOT / "datasets/requests/DS-3-A-legacy.json"

def gate(request, translated, registry, legacy):
    plan = prepare_plan(request, registry, legacy)
    require(request["experiment_id"] == "DS-3-A", "unreviewed experiment")
    require(plan["legacy_request"] == translated, "legacy request differs from canonical route")
    cases = plan["legacy_plan"]["cases"]
    require([(c["dataset"], c["sequence"], c["mode"]) for c in cases] == [
        ("rtk-slam", "construction_seq2", "cold"),
        ("msn-de", "07_1128_outdoor_campus", "cold"),
        ("i2nav-robot", "building00", "recover")], "unreviewed case scope")
    require(plan["execution_authorized"] is False and plan["legacy_plan"]["algorithm_build"] is False
            and plan["promotion"] is False, "unsafe plan")
    return dict(plan=plan, reviewed_data_only_execution=True, generic_execution=False, promotion=False)

def verify_receipt(case, manifest, comparison, locked):
    d, s, key = case["dataset"], case["sequence"], case["key"]
    require(re.fullmatch(r"[0-9a-f]{64}", key), "invalid contract key")
    for item in (manifest, comparison):
        require((item["dataset"], item["sequence"], item["contract_key"]) == (d, s, key), "receipt identity mismatch")
    require(manifest["schema_version"] == 1 and manifest["conversion_snapshot"] == case["snapshot"]
            and manifest["provider"] == case["provider"] and manifest["normalizer"] == case["normalizer"], "manifest contract mismatch")
    spec = locked["datasets"][d]
    counts = spec["sequences"][s]["counts"]
    if isinstance(counts, list):
        roles = ("imu", "lidar", "gnss") if d == "msn-de" else ("lidar", "imu", "gnss")
        counts = {spec["topics"][role]: n for role, n in zip(roles, counts)}
    require(manifest["roles"] == spec["topics"] and manifest["reference_scope"] == spec["reference_scope"]
            and manifest["reference_evaluation_only"] is True, "reference/role contract mismatch")
    require(any(p.startswith("reference/") for p in manifest["files"])
            and any(p.startswith("sensors/") for p in manifest["files"]), "missing isolated payload")
    require(comparison["bundle_pass"] is True and comparison["input_reference_isolation"] is True
            and comparison["algorithm_build"] is False and comparison["promotion"] is False, "bundle gate failed")
    require(comparison["topic_counts"] == counts == {t: x["count"] for t,x in manifest["topic_inventory"].items()}, "locked topic counts differ")
    return {"dataset": d, "sequence": s, "mode_requested": case["mode"], "contract_key": key,
            "topic_counts": counts, "bundle_pass": True, "reference_evaluation_only": True}

def unique(root, name):
    files = list(root.rglob(name))
    require(len(files) == 1, "missing or duplicate receipt: " + name)
    return read(files[0])

def audit(review, artifacts, locked):
    require(review["reviewed_data_only_execution"] is True and review["generic_execution"] is False
            and review["promotion"] is False, "missing reviewed data-only gate")
    cases = review["plan"]["legacy_plan"]["cases"]
    expected = {"v2-p1-06-" + c["id"] + "-compact" for c in cases}
    require({p.name for p in artifacts.iterdir() if p.is_dir()} == expected, "missing or unexpected case artifact")
    rows = []
    for case in cases:
        directory = artifacts / ("v2-p1-06-" + case["id"] + "-compact")
        rows.append(verify_receipt(case, unique(directory,"bundle-manifest.json"), unique(directory,"comparison.json"), locked))
    return {"cases": rows, "all_pass": True, "algorithm_build": False, "promotion": False,
            "scope": "runner-side verified bundle receipts only; not accuracy or durable raw payload storage"}

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("gate", "audit"))
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--review", type=Path)
    p.add_argument("--artifacts", type=Path)
    a = p.parse_args()
    require(not a.out.exists(), "refusing to overwrite receipt")
    locked = read(LEGACY)
    if a.action == "gate":
        result = gate(read(REQUEST), read(TRANSLATED), read(CATALOG), locked)
    else:
        require(a.review and a.artifacts, "audit needs review and artifacts")
        result = audit(read(a.review), a.artifacts, locked)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(result, indent=2) + "\n")
    print("PASS:", a.action)

if __name__ == "__main__":
    main()
