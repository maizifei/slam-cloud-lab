#!/usr/bin/env python3
"""Use the frozen renderer; inject only an explicitly selected shared profile."""
import argparse
from pathlib import Path
p=argparse.ArgumentParser()
p.add_argument('--i2nav',action='store_true')
a=p.parse_args()
def edit(path,old,new):
    f=Path(path);s=f.read_text()
    if s.count(old)!=1:raise ValueError(f'{path}: anchor count {s.count(old)}')
    f.write_text(s.replace(old,new))
marker="Path(sys.argv[2]).write_text(yaml.safe_dump({'/rtk_hf_estimator':{'ros__parameters':params}}))"
edit('scripts/render_params.py',marker,'''import os
if os.environ.get('V2_GATE_PROFILE'):
    profile=os.environ['V2_GATE_PROFILE']
    assert profile in ('native_10hz','msn_1hz_legacy','i2nav_1hz_legacy')
    params['adapter']['gnss_gate_profile']=profile
'''+marker)
if a.i2nav:
    marker="hf_bin=str(pathlib.Path('i2nav_hf_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator').resolve())"
    edit('i2nav/hf_short.py',marker,'''hf_bin=os.environ.get('V2_HF_BINARY') or str(pathlib.Path('i2nav_hf_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator').resolve())''')
