#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq=construction_seq2
mkdir -p "$evidence"
run_case(){
  local variant="$1" rate="$2" label="$3" out
  out="$evidence/$label"; mkdir -p "$out"
  echo "=== P0/P1 experiment $label ==="
  local start=$SECONDS
  if bash "$root/scripts/replay.sh" "$bag" "$out" "$rate" "$variant" &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"
    echo "::warning::Experiment $label failed; independent variants will be preserved"
    return 1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
# Repeat the fast baseline before running single-variable alternatives.
run_case baseline 8 baseline_rate8
run_case baseline 8 baseline_repeat_rate8
for variant in tilt_walk rigid_walk single_alignment time_gate; do
  run_case "$variant" 8 "${variant}_rate8" || true
done
selected="$(python3 "$root/scripts/compare_p0.py" "$evidence" screen)"
echo "8x screening candidate: $selected"
# Fresh instrumented reference for comparison; do not use GT-selected configs as defaults.
run_case baseline 1 baseline_rate1
run_case baseline 3 baseline_rate3
if [[ "$selected" != none ]]; then
  run_case "$selected" 1 "${selected}_rate1" || true
  run_case "$selected" 3 "${selected}_rate3" || true
fi
python3 "$root/scripts/compare_p0.py" "$evidence" report
