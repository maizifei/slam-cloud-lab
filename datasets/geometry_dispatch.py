"""Per-job identity and evidence gate for a reviewed DS-8 geometry dispatch.

This checker neither opens raw data nor invokes the solver. It binds an actual
geometry-only job to the committed dispatch plan and verifies the resulting
compact receipt against the previously verified DS6 geometry receipt.
"""
import argparse
import hashlib
import json
import re
from pathlib import Path

from datasets.cli import read, require

FIELDS = {"mode", "dataset", "sequence", "map_session"}
TRUE_FLAGS = ("artifact_hashes_verified", "unprivileged_geometry_decode",
              "reference_excluded", "read_only_boundary_verified")
FALSE_FLAGS = ("registration_ready", "algorithm_execution", "formal_accuracy", "promotion")


def select_case(plan, selection, evidence):
    require(set(selection) == FIELDS, "bad geometry selection schema")
    require(plan["reviewed_scope"] is True and plan["execution_authorized"] is False and
            plan["generic_execution"] is False and plan["promotion"] is False and
            re.fullmatch(r"[0-9a-f]{64}", plan["request_sha256"]),
            "invalid reviewed dispatch plan policy")
    matrix = plan["geometry_matrix"]
    require(set(matrix) == {"include"} and isinstance(matrix["include"], list),
            "bad geometry matrix")
    require(all(isinstance(c, dict) and set(c) == FIELDS for c in matrix["include"]),
            "bad geometry matrix row schema")
    require(sum(c == selection for c in matrix["include"]) == 1,
            "geometry case not uniquely present in reviewed request matrix")
    require(evidence["promotion"] is False and evidence["generic_execution"] is False,
            "unsafe qualification evidence")
    rows = [r for r in evidence["geometry"]
            if all(r[k] == selection[k] for k in FIELDS)]
    require(len(rows) == 1, "missing or duplicate verified geometry evidence")
    row = rows[0]
    require(row["status"] == "verified_geometry_consumer" and
            row["runtime_admission"] is False, "unqualified geometry consumer")
    return row


def check_receipt(actual, archived, selection, row):
    require((actual["mode"], actual["dataset"], actual["query_session"], actual["map_session"])
            == (selection["mode"], selection["dataset"], selection["sequence"], selection["map_session"]),
            "actual geometry receipt identity mismatch")
    require(actual["query_count"] == row["query_count"],
            "actual geometry query count mismatch")
    require(all(actual[f] is True for f in TRUE_FLAGS) and
            all(actual[f] is False for f in FALSE_FLAGS) and
            actual["frame_status"] == actual["independence"] == "unverified",
            "actual geometry-only boundary failed")
    require(actual == archived, "actual compact receipt differs from locked DS6 receipt")
    return {"prior_receipt_artifact": row["receipt_artifact"],
            "compact_receipt_exact_match": True,
            "geometry_decode_pass": True, "reference_excluded": True,
            "registration_ready": False, "algorithm_execution": False,
            "formal_accuracy": False, "promotion": False}


def main():
    from datasets.preparation_ds6 import EVIDENCE, verify

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("case-check", "finish"))
    p.add_argument("--plan", type=Path, required=True)
    p.add_argument("--request", type=Path, required=True)
    p.add_argument("--mode", required=True)
    p.add_argument("--dataset", required=True)
    p.add_argument("--sequence", required=True)
    p.add_argument("--map-session", required=True)
    p.add_argument("--receipt", type=Path)
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()

    selection = {k: getattr(a, k) for k in FIELDS}
    plan = read(a.plan)
    require(hashlib.sha256(a.request.read_bytes()).hexdigest() == plan["request_sha256"],
            "committed request byte identity mismatch")
    row = select_case(plan, selection, verify())
    out = dict(selection, reviewed_matrix_match=True,
               prior_evidence_status=row["status"], query_count=row["query_count"],
               request_sha256=plan["request_sha256"],
               runtime_admission=False, generic_execution=False, promotion=False)
    if a.action == "finish":
        require(a.receipt is not None, "actual geometry receipt required")
        archived_path = EVIDENCE / str(row["receipt_artifact"]) / "geometry-consumer.json"
        out.update(check_receipt(read(a.receipt), read(archived_path), selection, row))
        out["actual_receipt_sha256"] = hashlib.sha256(a.receipt.read_bytes()).hexdigest()
        out["archive_receipt_sha256"] = hashlib.sha256(archived_path.read_bytes()).hexdigest()
    else:
        require(a.receipt is None, "unexpected receipt in case-check")
        out.update(geometry_decode_pass=False, algorithm_execution=False, formal_accuracy=False)

    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("x", encoding="utf-8") as f:
        f.write(json.dumps(out, indent=2) + "\n")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError) as error:
        raise SystemExit(str(error))
