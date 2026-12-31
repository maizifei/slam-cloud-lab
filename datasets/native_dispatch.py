"""Select exactly one request-authorized native matrix row and use its existing adapter.

The dispatch request selects reviewed routes only. This layer never mutates an
adapter, algorithm, data recipe, evaluation scope, or admission state.
"""
import argparse
import hashlib
import os
from pathlib import Path
import subprocess
import sys

from datasets.cli import ROOT, read, require
from datasets import runtime_native, runtime_extension

REQUEST = ROOT / "datasets/requests/DS-8-dispatch.json"
OUT = Path("evidence/native")
RUNNER = ROOT / "v2/runner/native.py"
ADAPTERS = {"runtime_native": runtime_native, "runtime_extension": runtime_extension}
FIELDS = {
    "dataset": "DATASET", "sequence": "SEQUENCE", "key": "CASE_KEY",
    "kind": "TRANSPORT_KIND", "adapter": "NATIVE_ADAPTER", "snapshot": "CASE_SNAPSHOT",
    "transport": "CASE_TRANSPORT", "hz": "CASE_HZ", "id": "CASE_ID",
}
RECEIPTS = {"runtime_native": "ds6-runtime-receipt.json",
            "runtime_extension": "ds7-runtime-receipt.json"}


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def original_plan(adapter):
    require(adapter in ADAPTERS, "unreviewed native adapter")
    p = ADAPTERS[adapter].result_plan()
    return p[0] if adapter == "runtime_native" else p


def selected_row(plan, env):
    require(plan["promotion"] is False and plan["generic_execution"] is False,
            "unsafe dispatcher state")
    rows = plan["native_matrix"]["include"]
    require(isinstance(rows, list) and all(isinstance(r, dict) for r in rows),
            "invalid native matrix")
    require(len({(r["dataset"], r["sequence"]) for r in rows}) == len(rows)
            and len({r["id"] for r in rows}) == len(rows),
            "duplicate native request rows")
    if "native_count" in plan:
        require(plan["native_count"] == len(rows), "native matrix count mismatch")
    matching = [r for r in rows if (r["dataset"], r["sequence"]) == (env["DATASET"], env["SEQUENCE"])]
    require(len(matching) == 1, "case was not selected by committed dispatch request")
    row = matching[0]
    require(row["adapter"] in ADAPTERS and
            all(str(row[k]) == env[v] for k, v in FIELDS.items()),
            "native matrix transport or identity differs")
    adapter_plan = original_plan(row["adapter"])
    require(adapter_plan["promotion"] is False, "underlying native route promoted")
    original = [r for r in adapter_plan["cases"]
                if (r["dataset"], r["sequence"]) == (row["dataset"], row["sequence"])]
    require(len(original) == 1 and all(row[k] == original[0][k] for k in FIELDS if k != "adapter"),
            "dispatch row differs from original reviewed adapter plan")
    return {k: row[k] for k in FIELDS}


def command_for(action, row):
    adapter = row["adapter"]
    require(adapter in ADAPTERS, "unreviewed adapter")
    if action == "configure":
        return [sys.executable, str(RUNNER), "configure", "--kind", row["kind"]]
    if adapter == "runtime_native" and action in ("prepare", "validate"):
        # DS6 already invokes the original frozen native consumer for these two
        # stages. DS7 extension has its own explicit archive-derived prepare gate.
        return [sys.executable, str(RUNNER), action]
    require(action in ("case-check", "publish", "restore", "prepare", "validate", "finish"),
            "unsupported native dispatch action")
    return [sys.executable, "-m", "datasets." + adapter, action]


def identity(row, path, request):
    return {"case": row, "request_sha256": sha(request), "dispatch_plan_sha256": sha(path),
            "request_file": str(request.relative_to(ROOT)), "generic_execution": False,
            "promotion": False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("case-check", "publish", "restore", "configure",
                                      "prepare", "validate", "finish"))
    p.add_argument("--plan", type=Path, default=OUT / "dispatch-plan.json")
    a = p.parse_args()
    require(REQUEST.is_file(), "committed dispatch request missing")
    plan = read(a.plan)
    row = selected_row(plan, os.environ)
    gate = identity(row, a.plan, REQUEST)
    if "request_sha256" in plan:
        require(plan["request_sha256"] == gate["request_sha256"], "dispatcher request digest differs")
    actual_gate = OUT / "ds8-native-selected.json"
    if a.action != "case-check":
        require(read(actual_gate) == gate, "request or selected route changed after review")
    subprocess.run(command_for(a.action, row), check=True)
    if a.action == "case-check":
        runtime_native.native.write(actual_gate, gate)
    if a.action == "finish":
        receipt_file = OUT / RECEIPTS[row["adapter"]]
        r = read(receipt_file)
        require((r["dataset"], r["sequence"], r["contract_key"], r["native_frozen_revision"]) ==
                (row["dataset"], row["sequence"], row["key"], row["snapshot"]),
                "underlying runtime receipt identity mismatch")
        require(all(r[k] is True for k in ("explicit_reviewed_replay", "replay_pass",
                    "evaluation_pass", "association_pass", "reference_excluded_during_replay"))
                and r["generic_execution"] is False and r["promotion"] is False,
                "underlying reviewed replay did not pass")
        hist = (r["historical_semantic_pass"] if row["adapter"] == "runtime_native"
                else r["historical_stamp_parity_claimed"])
        require(hist is (row["adapter"] == "runtime_native"), "historical parity policy changed")
        runtime_native.native.write(OUT / "ds8-native-dispatch-receipt.json", {
            **gate, "experiment_id": "DS8-A", "dataset": row["dataset"], "sequence": row["sequence"],
            "contract_key": row["key"], "adapter": row["adapter"],
            "underlying_runtime_receipt": receipt_file.name, "underlying_runtime_receipt_sha256": sha(receipt_file),
            "request_selected": True, "explicit_reviewed_replay": True, "replay_pass": True,
            "evaluation_pass": True, "association_pass": True, "reference_excluded_during_replay": True,
            "historical_stamp_parity_claimed": hist,
            "evaluation_scope": r["scope"] if row["adapter"] == "runtime_native" else r["evaluation_scope"],
        })


if __name__ == "__main__":
    main()
