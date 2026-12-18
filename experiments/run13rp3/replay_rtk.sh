#!/usr/bin/env bash
set -eo pipefail
bag="$1"; out="$2"; evalrepo="$3"; seq="$4"
mkdir -p "$out"
sha256sum "$bag"/* > "$out/converted_hashes.txt"
failed=0
for id in P00 P01; do
  case "$id" in P00) variant=rp3_control;; P01) variant=rp3_floor;; esac
  d="$out/$id"; mkdir -p "$d"
  python3 -c 'import shutil; assert shutil.disk_usage(".").free > 12*1024**3'
  start=$SECONDS
  if bash scripts/replay.sh "$bag" "$d" 1 "$variant" baseline &&
     python3 scripts/evaluate_online.py "$d" "$evalrepo" "$seq" &&
     python3 scripts/diagnose_p0.py "$d" "$evalrepo" "$seq" &&
     python3 scripts/run9_metrics.py "$d" "$evalrepo" "$seq" "$bag" &&
     python3 scripts/run10_metrics.py "$d" "$evalrepo" "$seq"; then
    echo pass > "$d/status.txt"
  else
    echo failed > "$d/status.txt";failed=1
  fi
  echo "$((SECONDS-start))" > "$d/wall_seconds.txt"
  if [[ "$failed" -ne 0 ]]; then break; fi
done
sha256sum -c "$out/converted_hashes.txt" || failed=1
python3 experiments/run13rp1/receipts.py verify "$out" || failed=1
test "$failed" -eq 0
python3 experiments/run13e2c/audit.py results "$out" "$out/association_audit.json"
python3 experiments/run13e2c/audit_gate.py "$out" "$out/association_audit.json" "$out/explicit_gate_audit.json"
PYTHONPATH=experiments/run13e2c python3 experiments/run13rp1/compare_rtk.py "$out" "$seq"
python3 experiments/run13e2c/reference_attitude.py "$out" "$out/reference_attitude_stats.json" rtk "$evalrepo/data/$seq/rtk.txt"
python3 experiments/run13rp3/result.py rtk "$seq" "prior-rp1/run13rp1/$seq" "$out" "$out"
