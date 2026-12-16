"""Explicit 2x2 rotation / post-lock translation Walk; common association scheduling."""
from pathlib import Path
p=Path("scripts/render_params.py")
s=p.read_text()
marker="elif variant=='rigid_walk':"
assert s.count(marker)==1
block="""elif variant in ('e2b_default','e2b_rot','e2b_trans','e2b_combined'):
    # Identical initial and post-lock rotational random walk, independent of translation.
    default_walk=[.005,.005,.01,.03,.03,.05]
    rot=[.0001,.0001,.001] if variant in ('e2b_rot','e2b_combined') else default_walk[:3]
    trans=[.003,.003,.005] if variant in ('e2b_trans','e2b_combined') else default_walk[3:]
    params['adapter']['walk']=rot+default_walk[3:]
    params['adapter']['post_lock_walk']=rot+trans
    params['adapter']['alignment_policy']='hold'
    params['adapter']['gnss_quality_mode']='recovery'
    params['adapter']['hold_clock_mode']='raw_entry_trusted_exit'
    params['adapter']['c1_diagnostics']=True
    params['adapter']['factor_delay_s']=.080
    params.setdefault('sensor_params',{})['createStateEveryNthImuMeasurement']=4
"""
p.write_text(s.replace(marker,block+marker))
