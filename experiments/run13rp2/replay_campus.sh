#!/usr/bin/env bash
set -eo pipefail
mkdir -p evidence/run13e2c /tmp/rp2-params
B=evidence/run13b
E=evidence/run13e2c
python3 experiments/run13rp1/receipts.py selftest
python3 experiments/run13rp2/qualify.py "$MSN_SEQUENCE" prepare
python3 experiments/run13e2c/audit.py input data/msn_converted "$E/association_input.json"
if [[ "$MSN_SEQUENCE" == 06_* ]]; then
  python3 experiments/run13e2c/audit.py compare historical_campus/run13e2c/association_input.json "$E/association_input.json"
fi
python3 experiments/run13rp1/receipts.py prepare data/msn_converted "$B" "$B/receipt_conversion.json"
if [[ "$MSN_SEQUENCE" == 06_* ]]; then
  for name in imu lidar gnss; do cmp "$B/${name}_expected_ns.txt" "strict_campus06/run13e2dc/${name}_expected_ns.txt"; done
fi
ids=(C00 C10 C01 C11)
variants=(e2c_default e2c_tilt e2c_yaw e2c_combined)
for i in "${!ids[@]}"; do
  python3 scripts/render_params.py config/rtk_slam/experiment.yaml "/tmp/rp2-params/${ids[i]}.yaml" "/tmp/${ids[i]}" "${variants[i]}"
done
PYTHONPATH=experiments/run13e2c python3 - <<'PY'
import pathlib,yaml
from factorial import IDS,verify_parameters
p={v:yaml.safe_load(pathlib.Path('/tmp/rp2-params',v+'.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'] for v in IDS}
verify_parameters(p)
assert all(x['adapter']['gnss_rate_hz']==1 and x['adapter'].get('reference_walk_rotation_model','local_diagonal')=='local_diagonal' for x in p.values())
print("Frozen 1Hz local-diagonal parameter matrix PASS")
PY
cp -r /tmp/rp2-params evidence/rendered-parameter-matrix
sha256sum data/msn_converted/* > "$E/converted_hashes.txt"
failed=0
for i in "${!ids[@]}"; do
  python3 -c 'import shutil; assert shutil.disk_usage(".").free > 12*1024**3'
  rc=0
  bash scripts/replay.sh data/msn_converted "$B/${ids[i]}" 1 "${variants[i]}" baseline || rc=$?
  printf '%s %s %s\n' "${ids[i]}" "${variants[i]}" "$rc" | tee -a "$E/replay_exit_codes.txt"
  if [[ "$rc" -ne 0 ]]; then failed=1; break; fi
done
sha256sum -c "$E/converted_hashes.txt" || failed=1
python3 experiments/run13rp1/receipts.py verify "$B" || failed=1
test "$failed" -eq 0
ln -s C00 "$B/R0"
.msn-venv/bin/python experiments/run13c/evaluate.py
rm "$B/R0"
if [[ "$MSN_SEQUENCE" == 06_* ]]; then
  python3 experiments/run13e2c/check_reference.py historical_campus/run13b2/evaluation.json evidence/run13b2/evaluation.json "$E/historical_reference_contract.json"
  python3 experiments/run13e2c/check_reference.py strict_campus06/run13b2/evaluation.json evidence/run13b2/evaluation.json "$E/strict_reference_contract.json"
fi
python3 experiments/run13e2c/audit.py results "$B" "$E/association_audit.json"
python3 experiments/run13e2c/audit_gate.py "$B" "$E/association_audit.json" "$E/explicit_gate_audit.json"
.msn-venv/bin/python experiments/run13e2c/compare_msn.py
.msn-venv/bin/python experiments/run13e2c/quality_msn.py
python3 experiments/run13e2c/reference_attitude.py "$B" "$E/reference_attitude_stats.json" msn "$E/paired_metrics.json"
python3 experiments/run13rp2/qualify.py "$MSN_SEQUENCE" reference
