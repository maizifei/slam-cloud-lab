#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; evidence="$2"; evalrepo="$3"; seq="$4"; transfer="${5:-}"
mkdir -p "$evidence"
failed=0
run_case(){
  local variant="$1" rate="$2" label="$3" out start
  out="$evidence/$label"; mkdir -p "$out"; start=$SECONDS
  printf '{"adapter":"%s","gravity":"baseline","rate":%s,"sequence":"%s"}\n' "$variant" "$rate" "$seq" > "$out/case.json"
  echo "=== run9 $seq $label ==="
  if bash "$root/scripts/replay.sh" "$bag" "$out" "$rate" "$variant" baseline &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/run9_metrics.py" "$out" "$evalrepo" "$seq" "$bag"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"; echo "::warning::$seq $label failed; evidence preserved"; failed=1
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
run_case baseline 8 baseline_rate8
run_case baseline 8 baseline_repeat_rate8
for variant in tilt_walk single_alignment_time_gate hold tilt_hold tilt_hold_time_gate; do
  run_case "$variant" 8 "${variant}_rate8"
done
selected="$(python3 "$root/scripts/compare_run9.py" "$evidence" screen)"
echo "Local screening choice (Stadtgarten exploratory only): $selected"
if [[ "$seq" == construction_seq2 ]]; then
  transfer="$selected"
  if [[ "$transfer" == none ]]; then transfer=tilt_walk; fi
  printf '%s\n' "$transfer" > "$evidence/transfer.txt"
  printf '%s\n' "$selected" > "$evidence/screened.txt"
elif [[ -z "$transfer" || "$transfer" == none ]]; then
  echo "::error::Missing prespecified Seq2 transfer"; exit 1
fi
echo "Fixed rate-1 transfer: $transfer"
run_case baseline 1 baseline_rate1
run_case "$transfer" 1 "${transfer}_rate1"
if [[ "$seq" == construction_seq2 && "$transfer" != tilt_walk ]]; then
  run_case tilt_walk 1 tilt_walk_rate1
fi
python3 "$root/scripts/compare_run9.py" "$evidence" report "$transfer"
exit "$failed"
