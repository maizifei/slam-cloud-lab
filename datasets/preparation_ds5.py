"""Verify archived DS5 evidence; never treats data handoff as algorithm admission."""
import hashlib
import re
from pathlib import Path
from datasets.cli import ROOT, CATALOG, LEGACY, read, require, lookup
from datasets.execute import verify_receipt
from datasets.asset_contract import validate as validate_asset

EVIDENCE = ROOT / "datasets/preparation/DS5"
CASES = {
    ("rtk-slam", "construction_seq1"): 18250702642,
    ("rtk-slam", "stadtgarten_seq1"): 18251546784,
    ("msn-de", "06_1128_outdoor_campus"): 18250462751,
}
ASSETS = {
    "d07": (18249532999, "mag4d", "circle_day_fwd_rev_02", "circle_day_fwd_rev_06", 32, 32),
    "jeplo": (18248933894, "jeplo", "EIL_Mask2", "EIL_Mask1", 24, 17),
    "koide-outdoor": (18250126511, "koide", "outdoor_kidnap_a", "outdoor_map", 24, 23),
    "koide-indoor": (18250496670, "koide", "indoor_kidnap_02", "indoor_map", 24, 23),
}
PLAN = 18250051822
CLOSEOUT = 18249328257

def verify(previous, root=EVIDENCE):
    lock = read(root / "lock.json")
    require(lock["schema_version"] == 1 and lock["promotion"] is False
            and lock["run"] == 52772813671
            and lock["head"] == "6a73b422b0f7ad48e134e59c0056ada98fc29462", "invalid DS5 archive lock")
    ids = {str(a) for a in (*CASES.values(), *(a[0] for a in ASSETS.values()), PLAN, CLOSEOUT)}
    require(set(lock["artifacts"]) == ids, "unexpected DS5 artifact set")
    files = set()
    for aid, artifact in lock["artifacts"].items():
        require(re.fullmatch("[0-9a-f]{64}", artifact["zip_sha256"]), "invalid ZIP digest")
        for name, digest in artifact["members"].items():
            path = root / aid / name
            require(path.resolve().is_relative_to(root.resolve()) and path.is_file() and not path.is_symlink(),
                    "missing/unsafe DS5 receipt")
            require(hashlib.sha256(path.read_bytes()).hexdigest() == digest, "DS5 receipt hash changed: " + name)
            files.add(path)
    require(files == set(root.rglob("*.json")) - {root / "lock.json"}, "unexpected DS5 receipt")
    def get(aid, name):
        return read(root / str(aid) / name)

    closeout = get(CLOSEOUT, "closeout.json")
    require({k:v for k,v in closeout.items() if k != "fpv2_external_pin_compared"}
            == {k:v for k,v in previous.items() if k != "fpv2_external_pin_compared"},
            "DS4 archived closeout disagrees with current verification")
    plan = get(PLAN, "plan.json")
    require(plan["experiment_id"] == "DS-4-E" and plan["execution_authorized"] is False
            and plan["reference_evaluator_only"] is True and plan["promotion"] is False
            and plan["legacy_plan"]["algorithm_build"] is False and plan["legacy_plan"]["promotion"] is False,
            "unexpected DS5 data-only plan")
    legacy_cases = plan["legacy_plan"]["cases"]
    require(len(legacy_cases) == 3 and {(c["dataset"], c["sequence"]) for c in legacy_cases} == set(CASES),
            "DS5 cases differ from reviewed scope")
    rows = []
    for case in legacy_cases:
        d, s = case["dataset"], case["sequence"]
        aid = CASES[d, s]
        rd, rs = lookup(read(CATALOG), d, s)
        require((rd["id"], rs["id"]) == (d, s) and rs["bundle_route"] == "v2_data_legacy", "unregistered data route")
        manifest = get(aid, "legacy/data-evidence/bundle-manifest.json")
        comparison = get(aid, "legacy/data-evidence/comparison.json")
        row = verify_receipt(case, manifest, comparison, read(LEGACY))
        receipt = get(aid, "ds5-evidence/consumer-receipt.json")
        inputs = get(aid, "ds5-evidence/input-manifest.json")
        for item in (receipt, inputs):
            require((item["dataset"], item["sequence"], item["contract_key"]) ==
                    (d, s, row["contract_key"]), "DS5 consumer identity mismatch")
        require(all(receipt[k] is True for k in ("cold_publish", "warm_restore", "verified_payload",
                "unprivileged_readback", "reference_excluded"))
                and all(receipt[k] is False for k in ("provider_called_on_restore", "algorithm_build",
                "algorithm_execution", "promotion")) and receipt["storage_scope"] == "runner-local",
                "DS5 actual read-only consumer proof failed")
        require(all(inputs[k] == manifest[k] for k in ("roles", "observation", "topic_inventory")), "DS5 input metadata differs")
        require(inputs["files"] == {p: h for p, h in manifest["files"].items()
                if p.startswith("sensors/") or p == "calibration.json"}, "consumer view not sensor/calibration-only")
        rows.append(dict(row, status="verified_legacy_bundle", runtime_admission=False, consumer_handoff_verified=True,
                         receipt_artifact=aid, storage_scope="runner-local"))

    assets = []
    for mode, (aid, dataset, query, map_session, nq, nl) in ASSETS.items():
        receipt = get(aid, "asset-handoff.json")
        m = receipt["manifest"]
        view = validate_asset(m)
        require((receipt["mode"], m["dataset"], m["query_session"], m["map_session"], receipt["query_count"],
                 receipt["labeled_or_hypothesis_count"]) == (mode, dataset, query, map_session, nq, nl), "asset identity/count drift")
        require(sum(a["role"] == "query" for a in view["consumer"]) == nq
                and sum(a["role"] == "map" for a in view["consumer"]) == 1, "asset role count")
        require(all(receipt[k] is True for k in ("artifact_hashes_verified", "unprivileged_readback", "reference_excluded"))
                and all(receipt[k] is False for k in ("registration_ready", "promotion", "algorithm_execution"))
                and m["frame_status"] == "unverified" and m["independence"] == "unverified"
                and not view["execution_authorized"], "invalid asset qualification")
        assets.append({"mode": mode, "dataset": dataset, "query_session": query, "map_session": map_session,
                       "query_count": nq, "labeled_or_hypothesis_count": nl, "artifact": aid,
                       "scope": receipt["scope"], "consumer_handoff_verified": True, "registration_ready": False,
                       "runtime_admission": False})
    all_cases = previous["cases"] + rows
    require(len(all_cases) == 8 and len({(r["dataset"],r["sequence"]) for r in all_cases}) == 8,
            "unexpected combined preparation scope")
    return dict(previous, source_run=lock["run"], previous_source_run=previous["source_run"], cases=all_cases,
                verified_legacy_bundles=6, real_legacy_consumer_handoffs=3, asset_handoffs=assets,
                frozen_sample_query_count=sum(a["query_count"] for a in assets), generic_execution=False, promotion=False)
