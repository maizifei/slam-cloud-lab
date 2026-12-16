"""2x2 tilt axes / yaw axis, both translation phases fixed; e2br association protocol."""
from pathlib import Path
p=Path("scripts/render_params.py")
s=p.read_text()
marker="elif variant=='rigid_walk':"
assert s.count(marker)==1
block="""elif variant in ('e2c_default','e2c_tilt','e2c_yaw','e2c_combined'):
    # GTSAM rotational tangent x/y vs z; descriptive roll/pitch and yaw.
    rp=[.0001,.0001] if variant in ('e2c_tilt','e2c_combined') else [.005,.005]
    yaw=[.001] if variant in ('e2c_yaw','e2c_combined') else [.01]
    walk=rp+yaw+[.03,.03,.05]
    params['adapter']['walk']=walk
    params['adapter']['post_lock_walk']=list(walk)
    params['adapter']['alignment_policy']='hold'
    params['adapter']['gnss_quality_mode']='recovery'
    params['adapter']['hold_clock_mode']='raw_entry_trusted_exit'
    params['adapter']['c1_diagnostics']=True
    params['adapter']['factor_delay_s']=.080
    params.setdefault('sensor_params',{})['createStateEveryNthImuMeasurement']=4
"""
p.write_text(s.replace(marker,block+marker))
