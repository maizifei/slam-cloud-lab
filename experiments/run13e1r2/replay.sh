#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
prior="$5"
mkdir -p "$evidence"
python3 "$root/experiments/run13e1r2/audit.py" "$bag" "$evidence" "$prior"
sha256sum "$bag"/* > "$evidence/converted_hashes.txt"
failed=0
run_case(){
  local id="$1" variant="$2" out start
  out="$evidence/$id"; mkdir -p "$out"; start=$SECONDS
  printf '{"id":"%s","adapter":"%s","gravity":"baseline","rate":1,"sequence":"%s"}\n' "$id" "$variant" "$seq" > "$out/case.json"
  df -h . >> "$evidence/disk-replay.txt"
  python3 -c 'import shutil; assert shutil.disk_usage(".").free>12*1024**3, "disk reserve exhausted"'
  echo "=== Run13-E1 $seq $id $variant rate1 ==="
  if bash "$root/scripts/replay.sh" "$bag" "$out" 1 "$variant" baseline &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/run9_metrics.py" "$out" "$evalrepo" "$seq" "$bag" &&
     python3 "$root/scripts/run10_metrics.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"; echo "::warning::$id failed; evidence preserved"
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
# No cross-conversion reuse inside SG1: all six use the same DB3.
# One additional repeat per variant, at most three extra in total.
# Select the first integrity-valid attempt, never the best metric.
extra=0
for v in R0 V0 R2 R3 R4 R5; do
  case "$v" in
    R0) variant=tilt_hold_c1;;
    V0) variant=tilt_hold_recovery_hybrid_txyztight_v1_c1;;
    R2) variant=baseline;;
    R3) variant=hold;;
    R4) variant=hold_recovery_c5_legacy;;
    R5) variant=hold_recovery_c5_hybrid;;
  esac
  run_case "$v" "$variant"
  if ! python3 "$root/experiments/run13e1r2/check_case.py" "$evidence/$v" "$v"; then
    if [[ "$extra" -lt 3 ]]; then
      mkdir -p "$evidence/repeat_attempts"
      mv "$evidence/$v" "$evidence/repeat_attempts/${v}_attempt1"
      extra=$((extra+1))
      run_case "$v" "$variant"
    fi
  fi
  if ! python3 "$root/experiments/run13e1r2/check_case.py" "$evidence/$v" "$v"; then
    failed=1
  fi
done
sha256sum -c "$evidence/converted_hashes.txt"
python3 "$root/experiments/run13e1/compare.py" "$evidence" "$seq" || failed=1
exit "$failed"
