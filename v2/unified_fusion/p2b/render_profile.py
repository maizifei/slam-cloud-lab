#!/usr/bin/env python3
"""Runtime configuration adapter. No C++ patch and no algorithm selection by dataset."""
import os,runpy,sys
from pathlib import Path
import yaml
runpy.run_path(str(Path(__file__).with_name('render_params_legacy.py')),run_name='__main__')
profile=os.getenv('UNIFIED_PROFILE')
if profile is not None:
    rates={'native_10hz':10.,'msn_1hz_legacy':1.}
    rate=rates[profile]
    cfg=yaml.safe_load(Path(sys.argv[1]).read_text())
    assert float(cfg['gnss']['rate_hz'])==rate,'explicit profile mismatches sensor contract'
    p=Path(sys.argv[2]);params=yaml.safe_load(p.read_text())
    a=params['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert a['gnss_quality_mode']=='recovery' and a['hold_clock_mode']=='raw_entry_trusted_exit'
    assert 'gnss_gate_profile' not in a and float(a.get('gnss_rate_hz',rate))==rate
    a.update(gnss_gate_profile=profile,gnss_rate_hz=rate)
    p.write_text(yaml.safe_dump(params))
covariance_policy=os.getenv('P2E_COVARIANCE_POLICY')
if covariance_policy is not None:
    assert profile in ('native_10hz','msn_1hz_legacy') and covariance_policy in ('legacy_trace','causal_report_history')
    p=Path(sys.argv[2]);params=yaml.safe_load(p.read_text())
    a=params['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert 'gnss_covariance_policy' not in a
    a['gnss_covariance_policy']=covariance_policy
    p.write_text(yaml.safe_dump(params))
