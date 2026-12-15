"""Predeclared independent-regression diagnostics; scientific tradeoffs do not
become workflow failures. No re-ranking or changing parameters from test results.
"""
import json
from pathlib import Path

E = Path("evidence/run13c6")
M = json.loads((E / "paired/paired_metrics.json").read_text())
Q = json.loads((E / "paired/quality_recovery_report.json").read_text())
V = M["variants"]
# Absolute 5cm tolerance avoids unstable ratios around near-zero errors.
# These are screening margins, not claims of product acceptance criteria.
def screen(candidate, control):
    a, b = V[candidate], V[control]
    result = {}
    for k in ("rmse_3d", "rmse_xy", "rmse_z", "p95_3d"):
        x, y = a["common_reference"][k], b["common_reference"][k]
        result[k] = {"candidate": x, "control": y, "delta_m": x-y, "non_regression": x <= y+max(.05, .10*y)}
    for k in ("global_jump", "local_odom_jump"):
        x, y = a[k]["max_m"], b[k]["max_m"]
        result[k] = {"candidate": x, "control": y, "delta_m": x-y, "non_regression": x <= y+max(.05, .10*y)}
    return result
gap_rows = []
for v in ("R3", "R4", "R5"):
    for g in Q[v]["recovery_intervals"]:
        # An interval can be censored by a subsequent gap or end of recording.
        delay = g["first_submitted_delay_s"]
        gap_rows.append(dict(variant=v, interfix_s=g["interfix_s"],
            observed_return_s=g["observation_after_return_s"],
            first_submitted_delay_s=delay, hold_exit_delay_s=g["hold_exit_delay_s"],
            factors_inside_gap=g["gnss_factors_inside_gap"],
            no_submission_in_gap=g["gnss_factors_inside_gap"]==0,
            recovered_within_10s=(delay is not None and delay <= 10) if g["observation_after_return_s"]>=10 else None,
            peak_global=g["global_step_10s"], peak_local=g["local_step_10s"]))
out = dict(sequence="06_1128_outdoor_campus", reference_supported=M["reference_supported"],
    common_ref_n=M["common_ref_n"], common_fixed_n=M["common_fixed_n"],
    reference_rtk_holdout_rmse_m=M["reference_rtk_holdout_rmse_m"],
    margin="max(0.05 m, 10% of control); diagnostic, not a production requirement",
    comparison={f"{a}_vs_{b}":screen(a,b) for a,b in (("R5","R0"),("R5","R3"),("R4","R3"),("R5","R4"),("R3","R2"))},
    recovery=gap_rows,
    limitation="One held-out recording, same Campus dataset family; conditional reference, cannot independently establish absolute error or generalization. No retuning.")
(E / "heldout_assessment.json").write_text(json.dumps(out, indent=2))
print(json.dumps(out, indent=2))
