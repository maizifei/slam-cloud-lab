#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
prior="$5"
mkdir -p "$evidence"
python3 "$root/experiments/run13e1r/check_inputs.py" "$evidence" "$prior"
# Exact converted bytes and metadata, not merely matching message counts.
sha256sum -c "$prior/converted_hashes.txt"
sha256sum "$bag"/* > "$evidence/converted_hashes.txt"
for v in V0 R2 R3; do cp -a "$prior/$v" "$evidence/$v"; done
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
    echo failed > "$out/status.txt"; echo "::warning::$id failed; evidence preserved"; failed=1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
# Predeclared selection: first integrity-valid repeat only (never score-based).
# If a repeat still has timing rejects, retain it and repeat once without changes.
for v in R0 R4 R5; do
  case "$v" in
    R0) variant=tilt_hold_c1;;
    R4) variant=hold_recovery_c5_legacy;;
    R5) variant=hold_recovery_c5_hybrid;;
  esac
  run_case "$v" "$variant"
  if ! python3 "$root/experiments/run13e1r/check_case.py" "$evidence/$v"; then
    mkdir -p "$evidence/repeat_attempts"
    mv "$evidence/$v" "$evidence/repeat_attempts/${v}_attempt1"
    run_case "$v" "$variant"
  fi
done
sha256sum -c "$evidence/converted_hashes.txt"
python3 "$root/experiments/run13e1/compare.py" "$evidence" "$seq" || failed=1
exit "$failed"
