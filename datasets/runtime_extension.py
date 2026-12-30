"""DS7-A: three DS5 archive-qualified data routes to frozen C00 native replay.

Explicitly different from B1's historical stamp-parity request. The accepted
source, decoder, calibration, reference, metadata and inventory are pinned by DS5.
RTK SQLite byte variability is disclosed (DS6 established that it may vary); MSN
requires byte equality. Expected callbacks are derived from the verified current
DB by the unmodified frozen receipt extractor, then compared
to real replay callbacks. This is neither generic execution nor promotion.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from datasets.cli import ROOT, CATALOG, read, lookup, require
from datasets.preparation import verify_all
from datasets.preparation_ds5 import CASES, EVIDENCE

RUNNER = ROOT / "v2/runner/native.py"
sys.path.insert(0, str(RUNNER.parent))
import native

REVIEWED = {
    ("rtk-slam", "construction_seq1"): ("native-10hz", 18250702642,
        "official causal sparse control-point score"),
    ("rtk-slam", "stadtgarten_seq1"): ("native-10hz", 18251546784,
        "official causal sparse control-point score"),
    ("msn-de", "06_1128_outdoor_campus"): ("native-1hz", 18250462751,
        "Conditional ENU antenna reference; RTK-only translation; not independent ground truth"),
}
PROFILE = "lio-gnss-hf-legacy-c00-ds5-archive-replay"
ROLES = {"imu": "/livox/imu", "lidar": "/rtk/livox_lidar", "gnss": "/rtk/fixed"}
OUT = Path("evidence/native")
ALGORITHM = "042ed37914c387ba1b189786db3a2f1afbf44b94"


def archived_manifest(k):
    return read(EVIDENCE / str(REVIEWED[k][1]) / "legacy/data-evidence/bundle-manifest.json")


def i2nav_blocker(prep):
    """Immutable B2 cannot consume the DS4 re-normalized conversion metadata."""
    a = [p for p in prep["cases"] if (p["dataset"], p["sequence"]) == ("i2nav-robot", "building00")]
    require(len(a) == 1 and a[0]["status"] == "verified_legacy_bundle", "missing i2Nav DS4 preparation")
    m = read(ROOT / "datasets/preparation/DS4/18248050830/legacy/data-evidence/bundle-manifest.json")
    historical = read(ROOT / "v2/runner/recovery_catalog.json")["entries"]["i2nav-robot/building00"]
    old = historical["historic_bundle_payload"]
    new = {p: h for p, h in m["files"].items() if p != "source-receipt.json"}
    require(new.keys() == old.keys() and m["contract_key"] == a[0]["contract_key"], "i2Nav payload identity drift")
    changed = {p: {"historical_sha256": old[p], "prepared_sha256": new[p]} for p in old if old[p] != new[p]}
    require(set(changed) == {"conversion.json"}, "i2Nav recovery mismatch changed; review required")
    return {"dataset": "i2nav-robot", "sequence": "building00",
            "status": "blocked_immutable_B2_recovery_payload_mismatch", "changed_payload": changed,
            "historical_artifact": historical["artifact"], "runtime_scheduled": False,
            "scope": "DS4 preparation verified, B2 requires exact historic normalized payload; no gate relaxation",
            "promotion": False}


def result_plan():
    r = verify_all()
    require(r["source_run"] == 52772813671 and r["generic_execution"] is False and r["promotion"] is False,
            "unexpected DS5 preparation record")
    require(native.FROZEN == ALGORITHM and set(REVIEWED) == set(CASES)
            and not set(REVIEWED) & set(native.HISTORY), "scope must be separate from B1 history")
    rows = []
    for k, (transport, aid, _scope) in REVIEWED.items():
        d, s = lookup(read(CATALOG), *k)
        require((d["id"], s["id"]) == k and s["bundle_route"] == "v2_data_legacy",
                "canonical legacy route changed")
        a = [a for a in r["cases"] if (a["dataset"], a["sequence"]) == k]
        require(len(a) == 1, "missing or duplicate prepared case")
        a = a[0]
        require(a["status"] == "verified_legacy_bundle" and a["consumer_handoff_verified"] is True
                and a["bundle_pass"] is True and a["runtime_admission"] is False
                and a["reference_evaluation_only"] is True and a["receipt_artifact"] == aid,
                "unexpected preparation or handoff status")
        m = archived_manifest(k)
        c = native.case(*k)
        hz, kind = native.PROFILES[transport]
        require(m["contract_key"] == a["contract_key"] == c["contract_key"]
                and m["conversion_snapshot"] == c["snapshot"] == ALGORITHM, "native route key/snapshot changed")
        require(m["roles"] == ROLES and m["observation"]["gnss_hz"] == hz
                and m["observation"]["lidar"] == "livox_ros_driver2/msg/CustomMsg",
                "frozen native input semantics mismatch")
        require(a["topic_counts"] == {t: v["count"] for t, v in m["topic_inventory"].items()},
                "prepared record inventory drift")
        require(m["reference_evaluation_only"] is True and m["reference_scope"] == c["reference_scope"],
                "reference scope changed")
        rows.append(dict(dataset=k[0], sequence=k[1], id="--".join(k), snapshot=c["snapshot"],
                         key=c["contract_key"], transport=transport, kind=kind, hz=hz))
    return dict(experiment_id="DS7-A", fusion_profile=PROFILE, rate=1, variant="e2c_default",
                gravity="baseline", algorithm_revision=ALGORITHM, preparation_source_run=r["source_run"],
                cases=rows, explicit_reviewed_replay=True, archive_semantic_parity_required=True,
                rtk_db_byte_parity_required=False, msn_db_byte_parity_required=True,
                historical_stamp_parity_claimed=False, generic_execution=False, promotion=False,
                blocked=[i2nav_blocker(r)])


def selected_case(plan):
    k = os.environ["DATASET"], os.environ["SEQUENCE"]
    rows = [a for a in plan["cases"] if (a["dataset"], a["sequence"]) == k]
    require(len(rows) == 1, "matrix case not in explicitly reviewed plan")
    c = rows[0]
    require(c["key"] == os.environ["CASE_KEY"] and c["kind"] == os.environ["TRANSPORT_KIND"],
            "matrix key/transport mismatch")
    return c


def compare_files(actual, archive, dataset):
    require(actual.keys() == archive.keys(), "archive file membership changed")
    dbs = [p for p in archive if p.startswith("sensors/") and p.endswith(".db3")]
    require(len(dbs) == 1, "expected a single native SQLite DB")
    db = dbs[0]
    different = {p for p in archive if actual[p] != archive[p]}
    allowed = {db} if dataset == "rtk-slam" else set()
    require(different <= allowed, "DS5 archived file mismatch: " + ", ".join(sorted(different - allowed)))
    return dict(archive_db_bytes_match=actual[db] == archive[db], current_db_sha256=actual[db],
                archive_db_sha256=archive[db], rtk_db_byte_variability_allowed=dataset == "rtk-slam")


def compare_bundle(actual, archive):
    # Preserve all provenance and data semantics, including source and reference
    # file hashes, calibration and metadata. DS6 measured RTK SQLite bytes may vary.
    fields = sorted(k for k in (actual.keys() | archive.keys()) - {"files"}
                    if actual.get(k) != archive.get(k))
    file_paths = sorted(p for p in actual.get("files", {}).keys() | archive.get("files", {}).keys()
                        if actual.get("files", {}).get(p) != archive.get("files", {}).get(p))
    if fields or file_paths:
        native.write(OUT / "ds7-bundle-differences.json", dict(fields=fields, file_paths=file_paths,
                     archive_db_variability_policy="rtk-slam only; no other differences permitted",
                     promotion=False))
    require(not fields, "DS5 archived bundle metadata mismatch: " + ", ".join(fields))
    return compare_files(actual["files"], archive["files"], archive["dataset"])


def compare_input(actual, archive):
    expected = {k: archive[k] for k in ("dataset", "sequence", "contract_key", "roles",
                                        "observation", "topic_inventory")}
    require({k: v for k, v in actual.items() if k != "files"} == expected,
            "DS5 archive sensor/calibration metadata projection differs")
    expected_files = {k: h for k, h in archive["files"].items()
                      if k.startswith("sensors/") or k == "calibration.json"}
    return compare_files(actual["files"], expected_files, archive["dataset"])


def call_native(action, c):
    subprocess.run([sys.executable, str(RUNNER), action, "--dataset", c["dataset"],
                    "--sequence", c["sequence"]], check=True)


def prepare(c, archive):
    """Generate expected callback stamps using frozen extractor; no old B1 claim."""
    view = Path("runner-input")
    m = native.check_input(view)
    parity = compare_input(m, archive)
    require(parity["current_db_sha256"] == read(OUT / "ds7-restore-check.json")["current_db_sha256"],
            "verified DB changed after restore")
    sys.path.insert(0, str(Path("experiments/run13rp1").resolve()))
    import receipts
    counts = {orig: m["topic_inventory"][name]["count"] for name, _, orig in receipts.TOPICS.values()}
    native.write(OUT / "receipt_conversion.json", {"written": counts})
    receipts.prepare(view / "sensors", OUT, OUT / "receipt_conversion.json")
    actual = read(OUT / "expected_receipt_manifest.json")
    require(set(actual) == set(receipts.TOPICS) and
            all(actual[k]["count"] == m["topic_inventory"][v[0]]["count"]
                for k, v in receipts.TOPICS.items()), "frozen callback expectation inventory mismatch")
    native.write(OUT / "comparison.json", dict(dataset=c["dataset"], sequence=c["sequence"],
        contract_key=c["key"], expected_header_stamps=actual, expected_from_verified_current_db=True,
        ds5_archive_semantic_parity_pass=True, current_db_sha256=parity["current_db_sha256"], historical_header_stamps_pass=None,
        historical_metadata_pass=None, historical_db_bytes_pass=None,
        historical_stamp_parity_claimed=False, promotion=False))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("plan", "case-check", "publish", "restore", "prepare", "validate", "finish"))
    a = p.parse_args()
    plan = result_plan()
    if a.action == "plan":
        native.write(OUT / "resolved-plan.json", plan)
        if "GITHUB_OUTPUT" in os.environ:
            with open(os.environ["GITHUB_OUTPUT"], "a") as f:
                f.write("matrix=" + json.dumps({"include": plan["cases"]}, separators=(",", ":")) + "\n")
        return
    c = selected_case(plan)
    k = (c["dataset"], c["sequence"])
    arch = archived_manifest(k)
    common = dict(dataset=k[0], sequence=k[1], contract_key=c["key"], promotion=False)
    if a.action == "case-check":
        native.write(OUT / "ds7-case-check.json",
            dict(**common, case=c, preparation_source_run=plan["preparation_source_run"],
                 explicit_reviewed_replay=True, generic_execution=False))
    elif a.action == "publish":
        parity = compare_bundle(read(Path("dataset-work/bundle/bundle-manifest.json")), arch)
        call_native("publish", c)
        native.write(OUT / "ds7-publish-check.json", dict(**common, **parity, prepared_semantic_parity=True))
    elif a.action == "restore":
        call_native("restore", c)
        parity = compare_input(read(OUT / "input-manifest.json"), arch)
        require(parity["current_db_sha256"] == read(OUT / "ds7-publish-check.json")["current_db_sha256"],
                "local CAS restored DB differs from verified publication")
        cached = read(OUT / "cache-receipt.json")
        require(cached["warm_restore"] is True and cached["verified_payload"] is True
                and cached["provider_called_on_restore"] is False and cached["reference_excluded"] is True,
                "frozen local CAS gate failed")
        native.write(OUT / "ds7-restore-check.json", dict(**common, **parity, prepared_semantic_parity=True,
                     reference_excluded=True))
    elif a.action == "prepare":
        prepare(c, arch)
    elif a.action == "validate":
        # B1's validator is the original exact actual-callback, association, factor
        # coverage and trajectory validity gate. Its B1 protocol receipt is preserved.
        call_native("validate", c)
    else:
        r = read(OUT / "execution-receipt.json")
        compare = read(OUT / "comparison.json")
        for item in (r, compare, read(OUT / "ds7-publish-check.json"), read(OUT / "ds7-restore-check.json")):
            require((item["dataset"], item["sequence"], item["contract_key"]) == (*k, c["key"])
                    and item["promotion"] is False, "runtime receipt identity drift")
        require(all(r[f] is True for f in ("exact_callbacks", "association_pass", "heading_locked",
                    "replay_pass", "evaluation_pass")) and r["accuracy_promotion"] is False,
                    "frozen callback/replay/evaluation gate failed")
        publish = read(OUT / "ds7-publish-check.json")
        restore = read(OUT / "ds7-restore-check.json")
        require(compare["expected_from_verified_current_db"] is True
                and compare["historical_stamp_parity_claimed"] is False
                and compare["historical_header_stamps_pass"] is None
                and publish["prepared_semantic_parity"] is True and restore["prepared_semantic_parity"] is True
                and publish["current_db_sha256"] == restore["current_db_sha256"] == compare["current_db_sha256"]
                and restore["reference_excluded"] is True,
                "archive proof missing")
        delivery = read(OUT / "sensor_delivery_audit.json")
        require(delivery["all_pass"] is True and delivery["expected"] == compare["expected_header_stamps"],
                "actual delivery differs from archive-derived expectation")
        evaluate = read(OUT / "evaluation.json")
        require((evaluate["dataset"], evaluate["sequence"]) == k and evaluate["scope"] == REVIEWED[k][2],
                "evaluation scope drift")
        require((OUT / "isolation.txt").read_text().startswith("PASS:"), "missing OS isolation")
        native.write(OUT / "ds7-runtime-receipt.json", dict(**common, experiment_id="DS7-A",
            fusion_profile=PROFILE, preparation_source_run=plan["preparation_source_run"],
            native_frozen_revision=ALGORITHM, evaluation_scope=evaluate["scope"], explicit_reviewed_replay=True,
            replay_pass=True, evaluation_pass=True, association_pass=True, exact_callbacks=True,
            prepared_semantic_parity=True, archive_db_bytes_match=publish["archive_db_bytes_match"],
            current_db_sha256=publish["current_db_sha256"], archive_db_sha256=publish["archive_db_sha256"],
            historical_stamp_parity_claimed=False,
            reference_excluded_during_replay=True, generic_execution=False))


if __name__ == "__main__":
    main()
