#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"
mkdir -p "$evidence"
failed=0
run_case(){
  local variant="$1" rate="$2" label="$3" out start
  out="$evidence/$label"; mkdir -p "$out"; start=$SECONDS
  printf '{"adapter":"%s","gravity":"baseline","rate":%s,"sequence":"%s"}\n' "$variant" "$rate" "$seq" > "$out/case.json"
  echo "=== run10 $seq $label ==="
  if bash "$root/scripts/replay.sh" "$bag" "$out" "$rate" "$variant" baseline &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/run9_metrics.py" "$out" "$evalrepo" "$seq" "$bag" &&
     python3 "$root/scripts/run10_metrics.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"; echo "::warning::$seq $label failed; evidence preserved"; failed=1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
run_case tilt_hold 8 tilt_hold_rate8
run_case tilt_hold 8 tilt_hold_repeat_rate8
for v in tilt_hold_innovation tilt_hold_recovery; do run_case "$v" 8 "${v}_rate8"; done
# Run both candidates at real time independently; target sequence is already inspected.
for v in tilt_hold tilt_hold_innovation tilt_hold_recovery; do run_case "$v" 1 "${v}_rate1"; done
python3 "$root/scripts/compare_run10.py" "$evidence"
exit "$failed"
