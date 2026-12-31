"""DS8 Building00 cold compatibility; never substitute a lock into historical B2 recovery."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from datasets.cli import CATALOG, read, require, lookup
from datasets.preparation import verify as verify_preparation, EVIDENCE
sys.path[:0] = [str(ROOT / "v2/runner"), str(ROOT / "v2/data")]
import native
import i2nav as b2

EXPERIMENT = "DS8-I2NAV-COLD-COMPAT"
PROFILE = "lio-gnss-hf-i2nav-ds4-cold-compat"
DS4_ARTIFACT = "18248050830"
DS4_PREFIX = EVIDENCE / DS4_ARTIFACT / "legacy/data-evidence"
DS4_CONVERSION = ROOT / "datasets/i2nav-compatibility/ds4-conversion.json"
DS4_CONVERSION_SHA = "f0d0b922335ba1560a7df97d48aa8435363e5546f3f04d8dc41cbfff4d4277fc"
DS4_ARTIFACT_SHA = "06f1bac1ef8ac8128875a52ea200c3cab1f8435e1edc1114dcefd26e9d374414"
CORE = b2.PAYLOAD_KEYS - {"conversion.json"}
GATES = {"runtime_ok", "lio_count", "lio_span", "lio_submitted", "hf_local_span",
         "sensor_monitor_imu", "sensor_monitor_gnss", "primary_received", "motion_heading_lock",
         "gnss_submissions", "global_span", "common_truth_overlap", "heading_lock_within_120s",
         "lio_max_gap_under_1s", "hf_global_max_gap_under_1s"}


def save(path, data):
    native.write(path, data)


def semantic_conversion(c):
    require(type(c["elapsed_s"]) in (float, int) and math.isfinite(c["elapsed_s"]) and
            c["elapsed_s"] > 0, "invalid converter wall time")
    # Only this measured, nondeterministic converter wall-clock field is excluded.
    return {k: v for k, v in c.items() if k != "elapsed_s"}


def check_timing(c, manifest):
    inv = manifest["topic_inventory"]
    require(c["counts"] == {k: v["count"] for k, v in inv.items()}, "conversion counts mismatch")
    require(c["first_ns"] == {k: v["first_record_ns"] for k, v in inv.items()} and
            c["last_ns"] == {k: v["last_record_ns"] for k, v in inv.items()},
            "per-topic timing projection mismatch")
    require(c["start_ns"] == min(v["first_record_ns"] for v in inv.values()) and
            c["end_ns"] == max(v["last_record_ns"] for v in inv.values()) + 1,
            "conversion timing projection mismatch")


def resolved():
    ds4 = verify_preparation()
    found = [x for x in ds4["cases"] if
             (x["dataset"], x["sequence"]) == ("i2nav-robot", "building00")]
    require(len(found) == 1 and found[0]["status"] == "verified_legacy_bundle" and
            found[0]["runtime_admission"] is False, "DS4 preparation not verified")
    d, s = lookup(read(CATALOG), "i2nav-robot", "building00")
    require(s["id"] == "building00" and s["bundle_route"] == "v2_data_legacy" and
            d["provider"] == "onedrive-rclone" and "lio_gnss_hf" in s["tracks"],
            "DS8 registry scope mismatch")
    spec = native.case("i2nav-robot", "building00")
    archived = read(DS4_PREFIX / "bundle-manifest.json")
    require(spec["contract_key"] == found[0]["contract_key"] == archived["contract_key"] and
            spec["snapshot"] == b2.FROZEN, "DS4 contract key or decoder changed")
    art = read(EVIDENCE / "lock.json")["artifacts"][DS4_ARTIFACT]
    require(art["run_id"] == 52759938260 and art["zip_sha256"] == DS4_ARTIFACT_SHA and
            native.digest(DS4_CONVERSION) == DS4_CONVERSION_SHA ==
            archived["files"]["conversion.json"], "DS4 original conversion lock mismatch")
    conv = read(DS4_CONVERSION)
    check_timing(conv, archived)
    semantic_conversion(conv)
    history = read(ROOT / "v2/runner/recovery_catalog.json")["entries"]["i2nav-robot/building00"]
    old = b2.validate_payload_lock(history["historic_bundle_payload"])
    require(set(archived["files"]) == b2.PAYLOAD_KEYS | {"source-receipt.json"} and
            all(archived["files"][k] == old[k] for k in CORE),
            "DS4 core differs from B2 historical payload")
    require(archived["files"]["conversion.json"] != old["conversion.json"],
            "historical mismatch scope must be reviewed explicitly")
    return dict(schema_version=1, experiment_id=EXPERIMENT, fusion_profile=PROFILE,
                dataset="i2nav-robot", sequence="building00", transport="i2nav-1hz",
                contract_key=spec["contract_key"], decoder_revision=b2.FROZEN,
                algorithm_revision=b2.FROZEN, rate=1, variant="recovery",
                source="new_locked_onedrive_cold", ds4_run=art["run_id"],
                ds4_artifact_id=DS4_ARTIFACT, ds4_artifact_zip_sha256=DS4_ARTIFACT_SHA,
                ds4_conversion_sha256=DS4_CONVERSION_SHA,
                ds4_conversion_exempt_fields=["elapsed_s"], historical_b2_artifact=history["artifact"],
                historical_b2_conversion_sha256=old["conversion.json"],
                b2_historical_recovery=False, historical_ds4_core_matches_b2=True,
                fresh_core_payload_verified=False, historical_b2_conversion_equal=False, historical_b2_conversion_bytes_unavailable=True,
                generic_execution=False, runtime_admission=False, promotion=False)


def check_bundle(spec, folder, plan):
    """Compare exact DS4 manifest and five historical payloads, never replace B2's payload lock."""
    m = native.verify(spec, folder)
    archived = read(DS4_PREFIX / "bundle-manifest.json")
    expected = archived["files"]
    require(plan["contract_key"] == m["contract_key"], "DS8 bundle identity mismatch")
    require(set(m["files"]) == set(expected), "DS8 bundle file membership mismatch")
    for k in expected.keys() - {"conversion.json"}:
        require(m["files"][k] == expected[k], "DS4 payload hash mismatch: " + k)
    # Comparison-only copy of manifest; actual conversion bytes/hash remain unchanged.
    normalized = dict(m, files=dict(m["files"], **{"conversion.json": expected["conversion.json"]}))
    require(normalized == archived, "DS4 manifest/inventory/role contract mismatch")
    old = read(ROOT / "v2/runner/recovery_catalog.json")["entries"]["i2nav-robot/building00"]["historic_bundle_payload"]
    require(all(m["files"][k] == old[k] for k in CORE), "B2 core byte mismatch")
    c = read(folder / "conversion.json")
    h = read(DS4_CONVERSION)
    check_timing(c, m)
    # Compare canonical exact JSON encoding; even a single nanosecond or field difference fails.
    require(json.dumps(semantic_conversion(c), sort_keys=True, separators=(",", ":"), allow_nan=False) ==
            json.dumps(semantic_conversion(h), sort_keys=True, separators=(",", ":"), allow_nan=False),
            "DS4 conversion metadata differs beyond elapsed_s")
    require(c["bag_bytes"] == sum((folder / k).stat().st_size for k in m["files"] if k.startswith("sensors/")),
            "conversion bag byte accounting mismatch")
    return m, dict(fresh_conversion_sha256=m["files"]["conversion.json"],
                   fresh_elapsed_s=c["elapsed_s"], ds4_elapsed_s=h["elapsed_s"],
                   ds4_exact_semantic_conversion=True, ignored_nonsemantic_fields=["elapsed_s"],
                   historical_b2_full_payload_equal=False,
                   historical_b2_conversion_equal=False, historical_b2_recovery=False,
                   historical_b2_core_payload_equal=True, ds4_source_receipt_equal=True)


def publish(plan, bundle, store, view, out):
    spec = native.case("i2nav-robot", "building00")
    m, comparison = check_bundle(spec, bundle, plan)
    # Native CAS exact local publish and restore; no provider inside the restore.
    native.publish(spec, bundle, store)
    m2, comparison2 = check_bundle(spec, store / spec["contract_key"], plan)
    require(m == m2 and comparison == comparison2, "CAS publish changed input")
    public = native.restore(spec, store, view)
    require(native.check_input(view) == public, "consumer input changed on restore")
    require(public["files"] == {k: v for k, v in m["files"].items()
                               if k.startswith("sensors/") or k == "calibration.json"},
            "unexpected consumer payload")
    save(out / "input-manifest.json", public)
    save(out / "compatibility-receipt.json", dict(**comparison,
         experiment_id=EXPERIMENT, fusion_profile=PROFILE, contract_key=spec["contract_key"],
         manifest_sha256=native.digest(store / spec["contract_key"] / "bundle-manifest.json"),
         local_publish=True, warm_restore=True, verified_payload=True,
         provider_called_on_restore=False, reference_excluded=True, generic_execution=False,
         runtime_admission=False, promotion=False))


def split(out, frozen, generated):
    replay, evaluator = b2.split(frozen.read_text())
    generated.mkdir(exist_ok=False)
    (generated / "replay.py").write_text(replay)
    (generated / "evaluator.py").write_text(evaluator)
    save(out / "runner-source.json", dict(frozen_sha256=native.digest(frozen),
         replay_sha256=native.digest(generated / "replay.py"),
         evaluator_sha256=native.digest(generated / "evaluator.py"),
         split_after_shutdown=True, frozen_b2_split_unchanged=True))


def validate(plan, store, view, out):
    spec = native.case("i2nav-robot", "building00")
    folder = store / spec["contract_key"]
    m, comparison = check_bundle(spec, folder, plan)
    public = native.check_input(view)
    require(public == read(out / "input-manifest.json"), "consumer input changed during replay")
    receipt = read(out / "compatibility-receipt.json")
    require(receipt["manifest_sha256"] == native.digest(folder / "bundle-manifest.json") and
            all(receipt[k] == v for k, v in comparison.items()), "CAS/evidence changed during replay")
    # Same frozen B2 evaluator plus full-run delivery/association gates, original metadata
    # recovery-only identity check is not called with a substitute lock.
    runtime = read(out / "runtime.json")
    g = read(out / "gates.json")
    summary = read(out / "adapter_summary.json")
    accuracy = read(out / "accuracy.json")
    require(runtime["mode"] == "full" and runtime["rate"] == 1 and
            runtime["variant"] == "recovery" and set(g) == GATES and
            all(v is True for v in g.values()), "legacy full-run gates failed")
    require(accuracy["status"] == "diagnostic" and accuracy["common_samples"] >= 10800,
            "missing evaluation")
    sys.path.insert(0, str(ROOT / "v2/p1/repeat"))
    from report import factor_trace
    rows, _, counts, _ = factor_trace(out / "hf.log", "i2nav-robot")
    max_dt = max(abs(r[4]) for r in rows if r[2] == "buffered")
    bad = sum(n for k, n in counts.items() if not k.endswith(":buffered"))
    audit = dict(counts=counts, association_rejects=bad, max_abs_buffered_dt_s=max_dt,
                 association_pass=bad == 0 and max_dt <= .0250001 and
                 counts.get("LioAbsolute:buffered") == summary["lio_submitted"] and
                 counts.get("OEM7_position:buffered") == summary["gnss_submitted"])
    save(out / "association_audit.json", audit)
    require(audit["association_pass"], "factor association audit failed")
    save(out / "execution-receipt.json", dict(experiment_id=EXPERIMENT, fusion_profile=PROFILE,
         dataset="i2nav-robot", sequence="building00", contract_key=spec["contract_key"],
         replay_pass=True, evaluation_pass=True, association_pass=True,
         heading_locked=summary["heading_locked"], monitor_received=runtime["monitor_received"],
         exact_callbacks=None, callback_scope="frozen B2 monitor counts and full-run gates, not B1 exact callback traces",
         lio_received=summary["lio_received"], lio_submitted=summary["lio_submitted"],
         gnss_submitted=summary["gnss_submitted"], reference_scope=m["reference_scope"],
         historical_b2_recovery=False, historical_b2_full_payload_equal=False,
         historical_b2_core_payload_equal=True, ds4_exact_semantic_conversion=True,
         runtime_admission=False, promotion=False))
    save(out / "evaluation.json", dict(dataset="i2nav-robot", sequence="building00",
         scope=m["reference_scope"], metrics=accuracy,
         reference_sha256=m["files"]["reference/truth_mid360_enu_flu.tum"]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("plan", "split", "publish", "validate"))
    p.add_argument("--frozen", type=Path, default=Path("i2nav/hf_short.py"))
    p.add_argument("--generated", type=Path, default=Path("runner-generated"))
    p.add_argument("--bundle", type=Path, default=Path("dataset-work/bundle"))
    p.add_argument("--store", type=Path, default=Path("runner-store"))
    p.add_argument("--view", type=Path, default=Path("runner-input"))
    p.add_argument("--out", type=Path, default=Path("evidence/i2nav-ds8"))
    a = p.parse_args()
    plan = resolved()
    require(os.environ.get("CASE_KEY", plan["contract_key"]) == plan["contract_key"], "plan key changed")
    if a.action == "plan":
        save(a.out / "resolved-plan.json", plan)
        if "GITHUB_OUTPUT" in os.environ:
            with open(os.environ["GITHUB_OUTPUT"], "a") as f:
                f.write("key=" + plan["contract_key"] + "\n")
    elif a.action == "split":
        split(a.out, a.frozen, a.generated)
    elif a.action == "publish":
        publish(plan, a.bundle, a.store, a.view, a.out)
    else:
        validate(plan, a.store, a.view, a.out)


if __name__ == "__main__":
    main()
