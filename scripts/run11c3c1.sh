#!/usr/bin/env bash
# Phase C3-C1: reference transition model by phase; real factor audit.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
test "$seq" = construction_seq2 || { echo "Run11-C3-C1 is Seq2 only"; exit 1; }
mkdir -p "$evidence"
failed=0
run_case(){
  local id="$1" variant="$2" out start
  out="$evidence/$id"; mkdir -p "$out"; start=$SECONDS
  printf '{"id":"%s","adapter":"%s","gravity":"baseline","rate":1,"sequence":"%s"}\n' "$id" "$variant" "$seq" > "$out/case.json"
  echo "=== Run11-C3-C1 $seq $id $variant rate1 ==="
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
# Nominal schedule only: mechanism study, no new priors or phase sweep.
run_case R0 tilt_hold_c1
run_case C0 tilt_hold_recovery_hybrid_txyztight_c1
run_case V0 tilt_hold_recovery_hybrid_txyztight_v1_c1
run_case D0 tilt_hold_recovery_hybrid_txyztight_v1_c1_probe
python3 "$root/scripts/compare_run11c3c1.py" "$evidence"
exit "$failed"
