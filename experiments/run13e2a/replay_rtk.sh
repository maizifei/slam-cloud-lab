#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
mkdir -p "$evidence"
sha256sum "$bag"/* > "$evidence/converted_hashes.txt"
failed=0
run_case(){
  local id="$1" variant="$2" out start
  out="$evidence/$id"; mkdir -p "$out"; start=$SECONDS
  printf '{"id":"%s","adapter":"%s","gravity":"baseline","rate":1,"sequence":"%s"}\n' "$id" "$variant" "$seq" > "$out/case.json"
  df -h . >> "$evidence/disk-replay.txt"
  python3 -c 'import shutil; assert shutil.disk_usage(".").free>12*1024**3, "disk reserve exhausted"'
  echo "=== Run13-E2A $seq $id $variant rate1 ==="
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
run_case A00 hold_recovery_c5_hybrid
run_case A10 tilt_hold_recovery_hybrid_txyztight_c1
run_case A01 hold_recovery_e2a_vertical
run_case A11 tilt_hold_recovery_hybrid_txyztight_v1_c1
sha256sum -c "$evidence/converted_hashes.txt"
python3 "$root/experiments/run13e2a/compare_rtk.py" "$evidence" "$seq" || failed=1
exit "$failed"
