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
  echo "=== Run13-E2B $seq $id $variant rate1 ==="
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
run_case B00 e2b_default
run_case B10 e2b_rot
run_case B01 e2b_trans
run_case B11 e2b_combined
sha256sum -c "$evidence/converted_hashes.txt"
python3 "$root/experiments/run13e2b/audit.py" results "$evidence" "$evidence/association_audit.json" || failed=1
python3 "$root/experiments/run13e2b/compare_rtk.py" "$evidence" "$seq" || failed=1
exit "$failed"
