"""Introduce default-walk/vertical-enabled condition only, without modifying existing variants."""
from pathlib import Path
p=Path("scripts/render_params.py");s=p.read_text()
marker="elif variant=='rigid_walk':"
assert s.count(marker)==1
block="""elif variant=='hold_recovery_e2a_vertical':
    params['adapter']['alignment_policy']='hold'
    params['adapter']['gnss_quality_mode']='recovery'
    params['adapter']['hold_clock_mode']='raw_entry_trusted_exit'
    params['adapter']['c1_diagnostics']=True
    params['adapter']['vertical_weight_enabled']=True
    params['adapter']['allow_phase_vertical_combination']=True
"""
p.write_text(s.replace(marker,block+marker))
