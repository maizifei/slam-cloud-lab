#!/usr/bin/env bash
# Phase C3-B1: reference transition model by phase; real factor audit.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
test "$seq" = construction_seq2 || { echo "Run11-C3-B1 is Seq2 only"; exit 1; }
mkdir -p "$evidence"
failed=0
run_case(){
  local id="$1" variant="$2" out start
  out="$evidence/$id"; mkdir -p "$out"; start=$SECONDS
  printf '{"id":"%s","adapter":"%s","gravity":"baseline","rate":1,"sequence":"%s"}\n' "$id" "$variant" "$seq" > "$out/case.json"
  echo "=== Run11-C3-B1 $seq $id $variant rate1 ==="
  if bash "$root/scripts/replay.sh" "$bag" "$out" 1 "$variant" baseline &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/run9_metrics.py" "$out" "$evalrepo" "$seq" "$bag" &&
     python3 "$root/scripts/run10_metrics.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"; echo "::warning::$id failed; evidence preserved"; failed=1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
# Same-batch baselines control for patch/logging and asynchronous replay.
run_case R0 tilt_hold
run_case E2 tilt_hold_recovery_hybrid
run_case PM tilt_hold_recovery_phase_minus
run_case PP tilt_hold_recovery_phase_plus
# Tight yaw only; translation/tilt noise unchanged.
run_case Y0 tilt_hold_recovery_hybrid_yawtight
run_case YM tilt_hold_recovery_phase_minus_yawtight
run_case YP tilt_hold_recovery_phase_plus_yawtight
# Upstream exact equality branch, same actual re-centering events.
run_case D0 tilt_hold_recovery_hybrid_deterministic
run_case DM tilt_hold_recovery_phase_minus_deterministic
run_case DP tilt_hold_recovery_phase_plus_deterministic
python3 "$root/scripts/compare_run11c3b.py" "$evidence"
exit "$failed"
