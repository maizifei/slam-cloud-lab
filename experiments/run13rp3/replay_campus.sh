#!/usr/bin/env bash
set -eo pipefail
B=evidence/run13b
E=evidence/run13e2c
prior=historical_campus
mkdir -p "$E" /tmp/rp3-params
python3 experiments/run13rp3/adapt_pair.py
python3 experiments/run13rp1/receipts.py selftest
python3 experiments/run13e2c/audit.py compare "$prior/run13b/input_audit.json" "$B/input_audit.json"
cp "$prior/run13b/receipt_conversion.json" "$B/receipt_conversion.json"
python3 experiments/run13e2c/audit.py input data/msn_converted "$E/association_input.json"
python3 experiments/run13e2c/audit.py compare "$prior/run13e2c/association_input.json" "$E/association_input.json"
python3 experiments/run13rp1/receipts.py prepare data/msn_converted "$B" "$B/receipt_conversion.json"
cmp "$prior/run13b/expected_receipt_manifest.json" "$B/expected_receipt_manifest.json"
ids=(P00 P01)
variants=(rp3_control rp3_floor)
for i in "${!ids[@]}"; do
  python3 scripts/render_params.py config/rtk_slam/experiment.yaml "/tmp/rp3-params/${ids[i]}.yaml" "/tmp/${ids[i]}" "${variants[i]}"
done
PYTHONPATH=experiments/run13e2c python3 - <<'PY'
import pathlib,yaml
from factorial import IDS,verify_parameters
p={v:yaml.safe_load(pathlib.Path('/tmp/rp3-params',v+'.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'] for v in IDS}
verify_parameters(p)
assert all(x['adapter']['gnss_rate_hz']==1 for x in p.values())
PY
cp -r /tmp/rp3-params evidence/rendered-parameter-matrix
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
ln -s P00 "$B/R0"
.msn-venv/bin/python experiments/run13c/evaluate.py
rm "$B/R0"
python3 experiments/run13e2c/check_reference.py "$prior/run13b2/evaluation.json" evidence/run13b2/evaluation.json "$E/reference_contract.json"
python3 experiments/run13e2c/audit.py results "$B" "$E/association_audit.json"
python3 experiments/run13e2c/audit_gate.py "$B" "$E/association_audit.json" "$E/explicit_gate_audit.json"
.msn-venv/bin/python experiments/run13e2c/compare_msn.py
.msn-venv/bin/python experiments/run13e2c/quality_msn.py
python3 experiments/run13e2c/reference_attitude.py "$B" "$E/reference_attitude_stats.json" msn "$E/paired_metrics.json"
python3 experiments/run13rp3/result.py campus "$MSN_SEQUENCE" "$prior" "$B" "$E"
