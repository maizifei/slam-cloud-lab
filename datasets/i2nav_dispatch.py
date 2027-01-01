"""Guard the DS9 request-selected i2Nav compatibility executor.

The underlying DS8 cold compatibility adapter and frozen B2 algorithm remain
unchanged. No historical B2 recovery or general runtime admission is implied.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from datasets.cli import require, read
from datasets.i2nav_compat import resolved, PROFILE, EXPERIMENT

REQUEST = ROOT / "datasets/requests/DS-9-dispatch.json"
OUT = Path("evidence/i2nav-ds8")


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def gate(request, plan, case, expected_request_sha256, compatibility=None):
    """Check the per-job re-resolved plan against its immutable request and adapter."""
    require(request.resolve() == REQUEST.resolve(), "unreviewed i2Nav dispatch request path")
    actual_sha256 = digest(request)
    require(re.fullmatch(r"[0-9a-f]{64}", expected_request_sha256) is not None and
            plan["request_sha256"] == actual_sha256 == expected_request_sha256,
            "i2Nav request digest differs from CI plan")
    require(plan["schema_version"] == 1 and
            plan["experiment_id"] == read(request)["experiment_id"] and
            plan["reviewed_scope"] is True and plan["execution_authorized"] is False and
            plan["generic_execution"] is False and plan["promotion"] is False,
            "unsafe or unrelated i2Nav dispatch plan")
    matrix = plan["i2nav_matrix"]
    require(isinstance(matrix, dict) and set(matrix) == {"include"} and
            isinstance(matrix["include"], list) and
            type(plan["i2nav_count"]) is int and plan["i2nav_count"] == len(matrix["include"]) == 1,
            "unsupported i2Nav matrix scope")
    require(isinstance(case, dict) and
            set(case) == {"dataset", "sequence", "key", "snapshot", "adapter", "id", "profile"} and
            matrix["include"] == [case], "i2Nav selected matrix row differs from request")
    c = resolved() if compatibility is None else compatibility
    expected = dict(dataset=c["dataset"], sequence=c["sequence"],
                    key=c["contract_key"], snapshot=c["algorithm_revision"],
                    adapter="i2nav_compat", id=c["dataset"] + "--" + c["sequence"],
                    profile=c["fusion_profile"])
    require(case == expected and c["experiment_id"] == EXPERIMENT and
            c["fusion_profile"] == PROFILE and c["dataset"] == "i2nav-robot" and
            c["sequence"] == "building00" and c["decoder_revision"] == c["algorithm_revision"] and
            c["rate"] == 1 and c["variant"] == "recovery" and
            c["source"] == "new_locked_onedrive_cold" and
            c["b2_historical_recovery"] is False and c["historical_b2_conversion_equal"] is False and
            c["generic_execution"] is False and c["runtime_admission"] is False and
            c["promotion"] is False, "i2Nav adapter compatibility identity mismatch")
    return dict(schema_version=1, experiment_id=plan["experiment_id"],
                request_sha256=actual_sha256, case=case, adapter_experiment_id=EXPERIMENT,
                reviewed_scope=True, dispatch_case_gate_pass=True,
                underlying_replay_completed=False, historical_b2_recovery=False,
                historical_b2_full_payload_equal=False, generic_execution=False,
                runtime_admission=False, promotion=False)


def finish(g, out):
    """Summarize actual unchanged DS8 compatibility gates, not another accuracy baseline."""
    require(read(out / "dispatch-gate.json") == g, "i2Nav dispatch gate evidence changed")
    execution = read(out / "execution-receipt.json")
    compatibility = read(out / "compatibility-receipt.json")
    evaluation = read(out / "evaluation.json")
    case = g["case"]
    require((execution["dataset"], execution["sequence"], execution["contract_key"]) ==
            (case["dataset"], case["sequence"], case["key"]) and
            execution["experiment_id"] == compatibility["experiment_id"] == EXPERIMENT and
            execution["fusion_profile"] == compatibility["fusion_profile"] == PROFILE and
            compatibility["contract_key"] == case["key"],
            "underlying i2Nav compatibility receipt identity mismatch")
    require(all(execution[k] is True for k in ("replay_pass", "evaluation_pass", "association_pass",
            "heading_locked", "historical_b2_core_payload_equal", "ds4_exact_semantic_conversion")) and
            all(compatibility[k] is True for k in ("verified_payload", "local_publish", "warm_restore",
            "reference_excluded", "ds4_source_receipt_equal", "ds4_exact_semantic_conversion",
            "historical_b2_core_payload_equal")) and
            execution["exact_callbacks"] is None and
            compatibility["ignored_nonsemantic_fields"] == ["elapsed_s"] and
            compatibility["historical_b2_conversion_equal"] is False and
            compatibility["provider_called_on_restore"] is False and
            compatibility["generic_execution"] is False,
            "underlying i2Nav compatibility gate failed")
    require(all(r[k] is False for r in (execution, compatibility)
                for k in ("historical_b2_recovery", "historical_b2_full_payload_equal",
                          "runtime_admission", "promotion")),
            "unexpected underlying historical or admission promotion")
    require((evaluation["dataset"], evaluation["sequence"]) == (case["dataset"], case["sequence"]) and
            evaluation["scope"] == execution["reference_scope"] and
            evaluation["metrics"]["status"] == "diagnostic" and
            evaluation["metrics"]["common_samples"] >= 10800,
            "missing underlying i2Nav diagnostic evaluation")
    return dict(g, underlying_replay_completed=True, replay_pass=True, evaluation_pass=True,
                association_pass=True, reference_excluded=True,
                historical_b2_core_payload_equal=True, ds4_exact_semantic_conversion=True,
                ignored_nonsemantic_fields=["elapsed_s"],
                exact_callbacks=None, callback_scope=execution["callback_scope"],
                diagnostic_reference_scope=execution["reference_scope"],
                receipt_sha256={p: digest(out / p) for p in
                                ("dispatch-gate.json", "execution-receipt.json",
                                 "compatibility-receipt.json", "evaluation.json")})


def write_new(path, obj):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as f:
        f.write(json.dumps(obj, indent=2, sort_keys=True) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("case-check", "finish"))
    p.add_argument("--request", type=Path, default=REQUEST)
    p.add_argument("--plan", type=Path, default=OUT / "dispatch-plan.json")
    p.add_argument("--out", type=Path, default=OUT)
    a = p.parse_args()
    case = json.loads(os.environ["DS9_CASE_JSON"])
    require(os.environ["CASE_KEY"] == case["key"], "i2Nav runner key differs from matrix")
    g = gate(a.request, read(a.plan), case, os.environ["DS9_REQUEST_SHA256"])
    if a.action == "case-check":
        write_new(a.out / "dispatch-gate.json", g)
    else:
        write_new(a.out / "dispatch-receipt.json", finish(g, a.out))


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError) as e:
        raise SystemExit(str(e))
