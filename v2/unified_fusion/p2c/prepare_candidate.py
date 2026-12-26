#!/usr/bin/env python3
"""Generate only a launch configuration from qualified old transport; never rewrite candidate C++."""
from pathlib import Path
import hashlib,json
p=Path("runner-generated/replay.py")
s=p.read_text()
old="i2nav_hf_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator"
new="v2_unified_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator"
assert s.count(old)==1
s=s.replace(old,new)
anchor="save('contract_used.json',"
assert s.count(anchor)==1
s=s.replace(anchor,"""# Explicit profile; original frozen sensor configuration and algorithm parameters remain unchanged.
param_path=out/'adapter_params.yaml'
params=yaml.safe_load(param_path.read_text())
aparams=params['/rtk_hf_estimator']['ros__parameters']['adapter']
assert variant=='recovery' and aparams['gnss_quality_mode']=='recovery'
assert aparams.get('alignment_policy','baseline')=='baseline'
assert float(aparams.get('factor_delay_s',0.))==0.
assert aparams['recovery']==2 and aparams['max_dt']==.035 and float(cfg['gnss']['rate_hz'])==1.
assert 'gnss_gate_profile' not in aparams
aparams.update(gnss_gate_profile='i2nav_1hz_legacy',gnss_rate_hz=1.)
param_path.write_text(yaml.safe_dump(params))
"""+anchor)
assert 'I2NAV_REFERENCE_DIR' not in s and 'truth_mid360_enu_flu.tum' not in s
compile(s,"p2c-candidate-launch","exec")
q=p.with_name("replay_candidate.py");q.write_text(s)
out=Path("evidence/candidate-build")
out.mkdir(parents=True,exist_ok=True)
(out/"launcher-receipt.json").write_text(json.dumps({"legacy_launcher_sha256":hashlib.sha256(p.read_bytes()).hexdigest(),"candidate_launcher_sha256":hashlib.sha256(q.read_bytes()).hexdigest(),"changes":"explicit profile/rate and candidate binary path only","reference_isolated":True},indent=2)+'\n')
