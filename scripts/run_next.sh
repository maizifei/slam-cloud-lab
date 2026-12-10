#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; stage="$4";seq=construction_seq2
mkdir -p "$evidence"
run_case(){
  local variant="$1" mode="$2" rate="$3" label="$4" out
  out="$evidence/$label"; mkdir -p "$out"
  printf '{"adapter":"%s","gravity":"%s","rate":%s}\n' "$variant" "$mode" "$rate" > "$out/case.json"
  echo "=== $stage experiment $label ==="
  local start=$SECONDS
  if bash "$root/scripts/replay.sh" "$bag" "$out" "$rate" "$variant" "$mode" &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/next_metrics.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt";echo "::warning::Experiment $label failed; evidence preserved";return 1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
run_case baseline baseline 8 baseline_rate8
run_case baseline baseline 8 baseline_repeat_rate8
if [[ "$stage" == run7 ]]; then
  for variant in single_alignment tilt_walk hold posterior split_hold long30 long60 long120 single_alignment_time_gate; do
    run_case "$variant" baseline 8 "${variant}_rate8" || true
  done
elif [[ "$stage" == run8 ]]; then
  for mode in fixed soft soft_strong; do
    run_case baseline "$mode" 8 "${mode}_rate8" || true
  done
else
  echo "Unknown stage: $stage";exit 1
fi
selected="$(python3 "$root/scripts/compare_next.py" "$evidence" "$stage" screen)"
echo "Screening candidate: $selected"
run_case baseline baseline 1 baseline_rate1
if [[ "$selected" != none ]]; then
  if [[ "$stage" == run7 ]]; then
    run_case "$selected" baseline 1 "${selected}_rate1" || true
    if [[ "$selected" == long* ]]; then run_case split_hold baseline 1 split_hold_rate1 || true; fi
  else
    run_case baseline "$selected" 1 "${selected}_rate1" || true
  fi
fi
python3 "$root/scripts/compare_next.py" "$evidence" "$stage" report
