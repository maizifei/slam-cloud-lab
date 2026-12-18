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
  echo "=== Run13-RP1 $seq $id $variant rate1 ==="
  if bash "$root/scripts/replay.sh" "$bag" "$out" 1 "$variant" baseline &&
     python3 "$root/scripts/evaluate_online.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/diagnose_p0.py" "$out" "$evalrepo" "$seq" &&
     python3 "$root/scripts/run9_metrics.py" "$out" "$evalrepo" "$seq" "$bag" &&
     python3 "$root/scripts/run10_metrics.py" "$out" "$evalrepo" "$seq"; then
    echo pass > "$out/status.txt"
  else
    echo failed > "$out/status.txt"; echo "::warning::$id failed; evidence preserved"; failed=1
    # Shared transport failure cannot establish a parameter contrast. Stop this sequence,
    # while fail-fast:false preserves other independent sequence jobs.
    if ! python3 - "$out/startup_gate.json" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
if not p.is_file():raise SystemExit(2)
d=json.loads(p.read_text())
if not (d.get("ready") and d.get("resumed")):raise SystemExit(2)
PY
    then
      echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
      echo "::error::$id failed before reliable player resume; no further cases on this sequence"
      exit 2
    fi
  fi
  echo "$((SECONDS-start))" > "$out/wall_seconds.txt"
}
run_case C00 e2c_default
run_case C10 e2c_tilt
run_case C01 e2c_yaw
run_case C11 e2c_combined
sha256sum -c "$evidence/converted_hashes.txt"
python3 "$root/experiments/run13e2c/audit.py" results "$evidence" "$evidence/association_audit.json" || failed=1
python3 "$root/experiments/run13e2c/audit_gate.py" "$evidence" "$evidence/association_audit.json" "$evidence/explicit_gate_audit.json" || failed=1
PYTHONPATH="$root/experiments/run13e2c" python3 "$root/experiments/run13rp1/compare_rtk.py" "$evidence" "$seq" || failed=1
python3 "$root/experiments/run13e2c/reference_attitude.py" "$evidence" "$evidence/reference_attitude_stats.json" rtk "$evalrepo/data/$seq/rtk.txt" || failed=1
exit "$failed"
