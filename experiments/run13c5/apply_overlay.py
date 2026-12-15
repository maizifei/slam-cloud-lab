"""Opt-in experiment overlay; do not change default renderer or prior variants."""
from pathlib import Path
p=Path('scripts/render_params.py');s=p.read_text()
marker="elif variant=='rigid_walk':"
assert s.count(marker)==1
block="""# Run13-C5: keep the original/default walk and isolate the existing GNSS
# recovery gate and Hold clock. No threshold changes and no new graph factors.
elif variant in ('hold_recovery_c5_legacy','hold_recovery_c5_hybrid'):
    params['adapter']['alignment_policy']='hold'
    params['adapter']['gnss_quality_mode']='recovery'
    params['adapter']['hold_clock_mode']='legacy' if variant.endswith('_legacy') else 'raw_entry_trusted_exit'
    params['adapter']['c1_diagnostics']=True
"""
p.write_text(s.replace(marker,block+marker))
