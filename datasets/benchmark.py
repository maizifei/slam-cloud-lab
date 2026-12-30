"""Offline, fail-closed planning for explicitly reviewed DS6/DS7 benchmark routes.

A plan identifies immutable workflow recipes and prior evidence, not execution
authorization. In particular, a geometry consumer check is not localization,
and candidate GNSS preparation is not a fusion benchmark.
"""
import argparse
import json
import re
from pathlib import Path

from datasets.cli import ROOT, CATALOG, LEGACY, read, validate, lookup, require

REQUEST = ROOT / "datasets/requests/DS-7-benchmark-reviewed-plan.json"
PROFILE = "lio-gnss-hf-legacy-c00"
NATIVE_WORKFLOW = ".github/workflows/dataset-ds6-native.yml"
ASSET_WORKFLOW = ".github/workflows/dataset-ds6-assets.yml"
CANDIDATE_WORKFLOW = ".github/workflows/dataset-ds6-gnss-candidates.yml"
RETRY_WORKFLOW = ".github/workflows/dataset-ds6-fpv2-gnss-r1.yml"

# This is a finite, reviewed recipe routing table, not a second discovery catalog.
# No entry is inferred solely from a historical track, provider or data bundle.
NATIVE = {
    ("rtk-slam", "construction_seq2"): "native-10hz",
    ("msn-de", "07_1128_outdoor_campus"): "native-1hz",
}
ASSETS = {
    ("mag4d", "circle_day_fwd_rev_02"): ("online_map", "d07", "circle_day_fwd_rev_06"),
    ("jeplo", "EIL_Mask2"): ("global_relocalization", "jeplo", "EIL_Mask1"),
    ("koide", "outdoor_kidnap_a"): ("global_relocalization", "koide-outdoor", "outdoor_map"),
    ("koide", "indoor_kidnap_02"): ("global_relocalization", "koide-indoor", "indoor_map"),
}
CANDIDATES = {
    ("mag4d", "campus_day_fwd_01"),
    ("mag4d", "circle_day_fwd_rev_06"),
}
RETRY = ("fpv2", "ugv_transition00")

# Existing reviewed workflows expose no per-case dispatch inputs. The candidate
# workflow still contains the original FPV2 qualification that failed in DS6.
# It must not be mistaken for an independently dispatchable MAG4D-only job.
WORKFLOW_SCOPE = {
    NATIVE_WORKFLOW: ("rtk-slam/construction_seq2", "msn-de/07_1128_outdoor_campus"),
    ASSET_WORKFLOW: ("mag4d/circle_day_fwd_rev_02", "jeplo/EIL_Mask2",
                     "koide/outdoor_kidnap_a", "koide/indoor_kidnap_02"),
    CANDIDATE_WORKFLOW: ("mag4d/campus_day_fwd_01", "mag4d/circle_day_fwd_rev_06",
                         "fpv2/ugv_transition00"),
    RETRY_WORKFLOW: ("fpv2/ugv_transition00",),
}
OP_FIELDS = {
    "frozen_native_replay": {"profile"},
    "geometry_smoke": {"map_session"},
    "candidate_prepare": set(),
    "candidate_retry": set(),
}


def row_for(evidence, category, key):
    matches = [r for r in evidence[category]
               if (r["dataset"], r["sequence"]) == key]
    require(len(matches) == 1, "missing or duplicate verified DS6 receipt")
    row = matches[0]
    require(row["runtime_admission"] is False, "unexpected runtime admission")
    return row


def plan_case(item, registry, evidence):
    require(isinstance(item, dict), "case must be an object")
    what = item.get("operation")
    require(what in OP_FIELDS and
            set(item) == {"operation", "track", "dataset", "sequence"} | OP_FIELDS[what],
            "invalid case schema or operation")
    d, s = lookup(registry, item["dataset"], item["sequence"])
    key = (d["id"], s["id"])
    track = item["track"]
    r = {"dataset": key[0], "sequence": key[1], "track": track,
         "operation": what, "registry_track_status": s["tracks"].get(track, {}).get("status"),
         "runtime_admission": False, "formal_accuracy_promotion": False,
         "reference_evaluator_only": True,
         "execution_authorized": False}
    if what == "frozen_native_replay":
        require(key in NATIVE and track == "lio_gnss_hf" and item["profile"] == PROFILE,
                "unreviewed native replay route/profile")
        require(r["registry_track_status"] == "frozen_reproduced_strict" and
                s["bundle_route"] == "v2_data_legacy", "native discovery qualification changed")
        row = row_for(evidence, "native", key)
        require(row["status"] == "verified_frozen_replay" and
                isinstance(row["contract_key"], str) and bool(row["contract_key"]) and
                isinstance(row["scope"], str) and bool(row["scope"]),
                "native DS6 replay not verified")
        r.update(workflow=NATIVE_WORKFLOW, job="native",
                 selector={"dataset": key[0], "sequence": key[1]},
                 evidence_status=row["status"], contract_key=row["contract_key"],
                 reference_scope=row["scope"], profile=PROFILE, transport=NATIVE[key],
                 acceptance="repeat exact frozen replay/evaluator gates; dataset-local scope only")
    elif what == "geometry_smoke":
        require(key in ASSETS, "unreviewed geometry route")
        reviewed_track, mode, map_session = ASSETS[key]
        require(track == reviewed_track and item["map_session"] == map_session,
                "unreviewed geometry track or map/query pair")
        # D07 is inventoried-only in discovery; Koide map sessions are asset
        # roles, not query registry sequences. Both are explicitly reviewed.
        row = row_for(evidence, "geometry", key)
        require(row["status"] == "verified_geometry_consumer" and row["mode"] == mode and
                row["map_session"] == map_session and row["query_count"] ==
                (32 if mode == "d07" else 24), "reviewed geometry receipt mismatch")
        r.update(workflow=ASSET_WORKFLOW, job="asset-geometry",
                 selector={"mode": mode}, map_session=map_session,
                 evidence_status=row["status"], query_count=row["query_count"],
                 acceptance="finite sampled XYZ and locked hashes; no registration or localization algorithm")
    elif what == "candidate_prepare":
        require(key in CANDIDATES and track == "lio_gnss_hf" and
                track in s["tracks"] and s["bundle_route"] is None,
                "unreviewed candidate preparation")
        row = row_for(evidence, "candidate", key)
        require(row["status"] == "verified_candidate_bundle" and
                row["source_verified"] is True and row["data_preparation_pass"] is True,
                "candidate preparation not verified")
        r.update(workflow=CANDIDATE_WORKFLOW, job="mag4d-gnss",
                 selector={"sequence": key[1]}, evidence_status=row["status"],
                 acceptance="repeat candidate-only source/IMU/LiDAR/GNSS preparation; no formal RTK or HF admission")
    else:
        require(key == RETRY and track == "lio_gnss_hf" and
                track in s["tracks"] and s["bundle_route"] is None,
                "unreviewed candidate retry")
        row = row_for(evidence, "candidate", key)
        require(row["status"] == "qualification_failed" and row["data_preparation_pass"] is False,
                "retry requires recorded failed DS6 qualification")
        r.update(workflow=RETRY_WORKFLOW, job="fpv2-gnss-r1", selector={},
                 evidence_status=row["status"], prior_source_verified=row["source_verified"],
                 retry_requires_review=True,
                 acceptance="explicit qualification retry only; failed predecessor is not admitted")
    return r


def prepare_plan(request, registry, legacy, evidence):
    validate(registry, legacy)
    require(isinstance(request, dict) and
            set(request) == {"schema_version", "experiment_id", "cases"} and
            type(request["schema_version"]) is int and request["schema_version"] == 1 and
            isinstance(request["experiment_id"], str) and
            re.fullmatch(r"DS-7-[A-Za-z0-9_-]+", request["experiment_id"]) and
            isinstance(request["cases"], list) and 1 <= len(request["cases"]) <= 9,
            "invalid DS7 request")
    require(evidence["promotion"] is False and evidence["generic_execution"] is False,
            "unsafe qualification evidence")

    cases, seen, groups = [], set(), {}
    for item in request["cases"]:
        route = plan_case(item, registry, evidence)
        key = (route["dataset"], route["sequence"], route["operation"])
        require(key not in seen, "duplicate canonical case")
        seen.add(key)
        cases.append(route)
        path = route["workflow"]
        group = groups.setdefault(path, [])
        group.append(route["dataset"] + "/" + route["sequence"])

    dispatch_groups = []
    for path, selected in groups.items():
        all_cases = WORKFLOW_SCOPE[path]
        dispatch_groups.append({"workflow": path, "requested_cases": selected,
                                "fixed_workflow_cases": list(all_cases),
                                "all_fixed_cases_requested": set(selected) == set(all_cases),
                                "per_case_dispatch_inputs": False,
                                "dispatch_requires_operator_review": True,
                                "includes_failed_ds6_fp_v2_route": path == CANDIDATE_WORKFLOW})
    return {"schema_version": 1, "experiment_id": request["experiment_id"],
            "evidence_scope": "archived DS6, not a live or future admission claim",
            "cases": cases, "workflow_groups": dispatch_groups,
            "dispatch_performed": False, "execution_authorized": False,
            "generic_execution": False, "promotion": False,
            "notes": "Offline plan only. Workflow/job selectors describe fixed reviewed routes;"
                     " they are not dispatch inputs or permission to launch a subset."}


def main():
    from datasets.preparation_ds6 import verify

    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("list")
    p = sub.add_parser("plan")
    p.add_argument("--request", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.action == "plan":
        require(not args.out.exists(), "refusing to overwrite plan")
    req = read(REQUEST if args.action == "list" else args.request)
    result = prepare_plan(req, read(CATALOG), read(LEGACY), verify())
    if args.action == "plan":
        args.out.parent.mkdir(parents=True, exist_ok=True)
        # Exclusive create prevents accidental overwrite.
        with args.out.open("x", encoding="utf-8") as f:
            f.write(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError) as error:
        raise SystemExit(str(error))
