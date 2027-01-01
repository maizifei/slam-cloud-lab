"""DS9 request binding for the existing native dispatch and frozen adapters.

This version selects only the native matrix from the independently reviewed v2
dispatcher; the separate i2Nav matrix cannot enter this adapter. It does not
modify DS8's gate or either frozen native runtime.
"""
import argparse
import os
from pathlib import Path
import subprocess

from datasets.cli import ROOT, read, require
from datasets import native_dispatch as nd

REQUEST = ROOT / "datasets/requests/DS-9-dispatch.json"
OUT = nd.OUT


def bound_selection(plan, path, request, env):
    require(request.is_file() and path.is_file(), "missing v2 request or dispatch plan")
    require(type(plan.get("native_count")) is int and plan["native_count"] >= 1,
            "native v2 matrix has no selected case")
    require(plan.get("request_sha256") == nd.sha(request), "v2 dispatch request digest differs")
    row = nd.selected_row(plan, env)
    return row, nd.identity(row, path, request)


def finish_receipt(row, gate, receipt_file):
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
    return {**gate, "experiment_id": "DS9-A", "dataset": row["dataset"], "sequence": row["sequence"],
            "contract_key": row["key"], "adapter": row["adapter"],
            "underlying_runtime_receipt": receipt_file.name, "underlying_runtime_receipt_sha256": nd.sha(receipt_file),
            "request_selected": True, "explicit_reviewed_replay": True, "replay_pass": True,
            "evaluation_pass": True, "association_pass": True, "reference_excluded_during_replay": True,
            "historical_stamp_parity_claimed": hist,
            "evaluation_scope": r["scope"] if row["adapter"] == "runtime_native" else r["evaluation_scope"]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("case-check", "publish", "restore", "configure",
                                      "prepare", "validate", "finish"))
    p.add_argument("--plan", type=Path, default=OUT / "dispatch-plan.json")
    a = p.parse_args()
    row, gate = bound_selection(read(a.plan), a.plan, REQUEST, os.environ)
    selected = OUT / "ds9-native-selected.json"
    if a.action != "case-check":
        require(read(selected) == gate, "v2 request or selected route changed after review")
    # Reuse DS8's exact adapter command map; in particular original B1 prepare
    # and validate run for runtime_native, and DS7 extension remains scoped.
    subprocess.run(nd.command_for(a.action, row), check=True)
    if a.action == "case-check":
        nd.runtime_native.native.write(selected, gate)
    if a.action == "finish":
        receipt_file = OUT / nd.RECEIPTS[row["adapter"]]
        nd.runtime_native.native.write(OUT / "ds9-native-dispatch-receipt.json",
                                       finish_receipt(row, gate, receipt_file))


if __name__ == "__main__":
    main()
