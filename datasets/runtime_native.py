"""DS6-A: explicit two-case replay of the frozen B1 runner, not generic admission.

A preparation receipt proves data only. This separate reviewed runner must retain
historical transport, decoder, calibration, record inventory and callback gates.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

from datasets.cli import ROOT, CATALOG, lookup, read, require
from datasets.preparation import verify

RUNNER = ROOT / "v2/runner/native.py"
sys.path.insert(0, str(RUNNER.parent))
import native

REVIEWED = {
    ("rtk-slam", "construction_seq2"): ("native-10hz", 18241501894,
        "official causal sparse control-point score"),
    ("msn-de", "07_1128_outdoor_campus"): ("native-1hz", 18241636591,
        "Conditional ENU antenna reference; RTK-only translation; not independent ground truth"),
}
ROLES = {"imu": "/livox/imu", "lidar": "/rtk/livox_lidar", "gnss": "/rtk/fixed"}
OUT = Path("evidence/native")


def archived_manifest(dataset, sequence):
    aid = REVIEWED[(dataset, sequence)][1]
    return read(ROOT / "datasets/preparation/DS4" / str(aid)
                / "data-evidence/bundle-manifest.json")


def result_plan():
    preparation = verify()
    require(preparation["promotion"] is False and preparation["generic_execution"] is False,
            "preparation does not permit generic execution")
    r = native.resolve(read(RUNNER.with_name("request.json")))
    require(r["promotion"] is False and r["rate"] == 1 and
            r["algorithm_revision"] == native.FROZEN, "changed native route")
    require({(c["dataset"], c["sequence"]) for c in r["cases"]} == set(REVIEWED)
            and len(r["cases"]) == len(REVIEWED), "unreviewed DS6-A scope")
    for c in r["cases"]:
        d, s = lookup(read(CATALOG), c["dataset"], c["sequence"])
        k = d["id"], s["id"]
        require(k == (c["dataset"], c["sequence"]), "canonical case mismatch")
        matches = [a for a in preparation["cases"] if (a["dataset"], a["sequence"]) == k]
        require(len(matches) == 1, "missing or duplicate preparation receipt")
        a = matches[0]
        m = archived_manifest(*k)
        require(a["status"] == "verified_legacy_bundle" and a["bundle_pass"] is True
                and a["runtime_admission"] is False and a["reference_evaluation_only"] is True,
                "prepared case not eligible for explicit review")
        require(a["contract_key"] == m["contract_key"] == c["key"] and
                m["conversion_snapshot"] == c["snapshot"], "case key/snapshot changed")
        require(c["transport"] == REVIEWED[k][0]
                and m["observation"]["lidar"] == "livox_ros_driver2/msg/CustomMsg"
                and m["observation"]["gnss_hz"] == c["hz"] and m["roles"] == ROLES,
                "archived native semantics incompatible")
        require(a["topic_counts"] == {t: v["count"] for t, v in m["topic_inventory"].items()},
                "prepared inventory changed")
        require(m["files"]["sensors/metadata.yaml"] == native.HISTORY[k]["metadata"],
                "archive metadata disagrees with frozen native history")
        if "db" in native.HISTORY[k]:
            require(next(v for p, v in m["files"].items() if p.startswith("sensors/") and p.endswith(".db3"))
                    == native.HISTORY[k]["db"], "archive DB disagrees with frozen native history")
    return r, preparation["source_run"]


def selected_case(plan):
    k = os.environ["DATASET"], os.environ["SEQUENCE"]
    rows = [c for c in plan["cases"] if (c["dataset"], c["sequence"]) == k]
    require(len(rows) == 1, "unexpected native case")
    c = rows[0]
    require(c["key"] == os.environ["CASE_KEY"] and c["kind"] == os.environ["TRANSPORT_KIND"],
            "matrix transport/contract differs from registry plan")
    return c


def check_manifest(m, archive):
    for field in ("dataset", "sequence", "contract_key", "roles", "topic_inventory", "observation"):
        require(m[field] == archive[field], "prepared bundle mismatch: " + field)
    for field in ("calibration.json", "sensors/metadata.yaml"):
        require(m["files"][field] == archive["files"][field], "prepared file mismatch: " + field)
    old = {k: v for k, v in archive["files"].items() if k.startswith("sensors/") and k.endswith(".db3")}
    new = {k: v for k, v in m["files"].items() if k.startswith("sensors/") and k.endswith(".db3")}
    require(new.keys() == old.keys(), "prepared DB members differ")
    equal = new == old
    if m["dataset"] == "msn-de":
        require(equal, "MSN DB byte hash changed")
    # B1 RTK native history intentionally locks metadata and header stamps, not DB bytes.
    return equal


def call_native(action, c):
    subprocess.run([sys.executable, str(RUNNER), action, "--dataset", c["dataset"],
                    "--sequence", c["sequence"]], check=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("plan", "case-check", "publish", "restore", "finish"))
    a = p.parse_args()
    plan, preparation_run = result_plan()
    if a.action == "plan":
        native.write(OUT / "resolved-plan.json", plan)
        native.write(OUT / "ds6-runtime-plan.json",
                     dict(plan=plan, experiment_id="DS6-A", preparation_source_run=preparation_run,
                          explicit_reviewed_replay=True, generic_execution=False, promotion=False))
        if "GITHUB_OUTPUT" in os.environ:
            with open(os.environ["GITHUB_OUTPUT"], "a") as f:
                f.write("matrix=" + json.dumps({"include": plan["cases"]}, separators=(",", ":")) + "\n")
        return
    c = selected_case(plan)
    k = c["dataset"], c["sequence"]
    arch = archived_manifest(*k)
    if a.action == "case-check":
        native.write(OUT / "ds6-case-check.json",
                     dict(case=c, preparation_source_run=preparation_run,
                          explicit_reviewed_replay=True, generic_execution=False, promotion=False))
    elif a.action == "publish":
        m = read(Path("dataset-work/bundle/bundle-manifest.json"))
        for field in ("conversion_snapshot", "provider", "normalizer", "reference_scope",
                      "reference_evaluation_only"):
            require(m[field] == arch[field], "bundle provenance changed: " + field)
        require({p: v for p, v in m["files"].items() if p.startswith("reference/")}
                == {p: v for p, v in arch["files"].items() if p.startswith("reference/")},
                "evaluator reference differs from prepared archive")
        same = check_manifest(m, arch)
        call_native("publish", c)
        native.write(OUT / "ds6-publish-check.json",
                     dict(dataset=k[0], sequence=k[1], contract_key=c["key"],
                          prepared_contract_match=True, prepared_db_bytes_match=same,
                          generic_execution=False, promotion=False))
    elif a.action == "restore":
        call_native("restore", c)
        m = read(OUT / "input-manifest.json")
        same = check_manifest(m, arch)
        cached = read(OUT / "cache-receipt.json")
        require(cached["warm_restore"] is True and cached["verified_payload"] is True
                and cached["provider_called_on_restore"] is False
                and cached["reference_excluded"] is True, "frozen CAS restore gate failed")
        require(set(m["files"]) == {p for p in arch["files"]
                                  if p.startswith("sensors/") or p == "calibration.json"},
                "unexpected consumer exposure")
        native.write(OUT / "ds6-restore-check.json",
                     dict(dataset=k[0], sequence=k[1], contract_key=c["key"],
                          prepared_contract_match=True, prepared_db_bytes_match=same,
                          reference_excluded=True, generic_execution=False, promotion=False))
    else:
        r = read(OUT / "execution-receipt.json")
        compare = read(OUT / "comparison.json")
        for item in (r, compare, read(OUT / "ds6-publish-check.json"), read(OUT / "ds6-restore-check.json")):
            require((item["dataset"], item["sequence"], item["contract_key"]) == (*k, c["key"])
                    and item["promotion"] is False, "receipt identity mismatch")
        for f in ("exact_callbacks", "association_pass", "heading_locked", "replay_pass", "evaluation_pass"):
            require(r[f] is True, "frozen replay/evaluator gate failed: " + f)
        require(r["accuracy_promotion"] is False and compare["historical_header_stamps_pass"] is True
                and compare["historical_metadata_pass"] is True, "historical native gate failed")
        if k[0] == "msn-de":
            require(compare["historical_db_bytes_pass"] is True, "MSN historical DB gate failed")
        evaluate = read(OUT / "evaluation.json")
        require((evaluate["dataset"], evaluate["sequence"]) == k
                and evaluate["scope"] == REVIEWED[k][2], "reference scope drift")
        require((OUT / "isolation.txt").read_text().startswith("PASS:"), "missing OS isolation evidence")
        native.write(OUT / "ds6-runtime-receipt.json",
                     dict(experiment_id="DS6-A", dataset=k[0], sequence=k[1], contract_key=c["key"],
                          preparation_source_run=preparation_run, native_frozen_revision=plan["algorithm_revision"],
                          scope=evaluate["scope"], explicit_reviewed_replay=True, replay_pass=True,
                          evaluation_pass=True, association_pass=True, historical_semantic_pass=True,
                          reference_excluded_during_replay=True, generic_execution=False, promotion=False))


if __name__ == "__main__":
    main()
