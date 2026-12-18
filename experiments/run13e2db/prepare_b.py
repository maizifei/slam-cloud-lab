#!/usr/bin/env python3
"""Runtime-only extension of E2C-R2-R2; do not edit the tracked baseline."""
from pathlib import Path
import sys

def replace(p, old, new):
    p=Path(p); s=p.read_text()
    assert s.count(old)==1, (str(p),old,s.count(old))
    p.write_text(s.replace(old,new,1))

def before():
    # The E2C overlay has already run. Use the same policy, delay and state rate.
    # Reuse its parameter code, with only the intended model / tilt differences.
    p=Path('scripts/render_params.py')
    s=p.read_text()
    start=s.index("elif variant in ('e2c_default','e2c_tilt','e2c_yaw','e2c_combined'):")
    end=s.index("elif variant=='rigid_walk':",start)
    block=s[start:end]
    for old,new in [('e2c_default','e2d_local_default'),('e2c_tilt','e2d_local_tight'),
                    ('e2c_yaw','e2d_gravity_default'),('e2c_combined','e2d_gravity_tight')]:
        block=block.replace(old,new)
    old="    yaw=[.001] if variant in ('e2d_gravity_default','e2d_gravity_tight') else [.01]"
    assert block.count(old)==1
    block=block.replace(old,"    yaw=[.01]\n    params['adapter']['reference_walk_rotation_model']='gravity_aligned' if variant in ('e2d_gravity_default','e2d_gravity_tight') else 'local_diagonal'")
    p.write_text(s[:end]+block+s[end:])
    # Adapt the existing, proven audit scripts in the runner scratch checkout.
    cases={'C00':'D00','C10':'D10','C01':'D20','C11':'D30'}
    for name in ('replay_rtk.sh','audit.py','audit_gate.py','compare_rtk.py','reference_attitude.py','factorial.py'):
        p=Path('experiments/run13e2c')/name
        s=p.read_text()
        for old,new in cases.items():
            assert old in s or (name=="compare_rtk.py" and old!="C00"),(p,old)
            s=s.replace(old,new)
        if name=='replay_rtk.sh':
            for old,new in [('e2c_default','e2d_local_default'),('e2c_tilt','e2d_local_tight'),('e2c_yaw','e2d_gravity_default'),('e2c_combined','e2d_gravity_tight')]:
                assert s.count(old)==1
                s=s.replace(old,new)
            s=s.replace('Run13-E2C','Run13-E2D-B')
        p.write_text(s)
    # Exact receipt audits unchanged except directory IDs.
    for name in ('experiments/run13e2cr2/audit_imu.py','experiments/run13e2cr2r2/audit_sensors.py'):
        p=Path(name); s=p.read_text()
        for old,new in cases.items():
            assert s.count(old)==1
            s=s.replace(old,new)
        p.write_text(s)
    p=Path('experiments/run13e2c/factorial.py')
    s=p.read_text()
    start=s.index('def expected('); end=s.index('def factor_counts(',start)
    p.write_text(s[:start]+'''def expected(v):
    rp=[.0001,.0001] if v in ("D10","D30") else DEFAULT[:2]
    walk=rp+DEFAULT[2:]
    model="gravity_aligned" if v in ("D20","D30") else "local_diagonal"
    return walk,walk,model
def flat(d,p=""):
    result={}
    for k,v in d.items():
        key=p+"."+k if p else k
        if isinstance(v,dict):result.update(flat(v,key))
        else:result[key]=v
    return result
def verify_parameters(params):
    ps={v:flat(params[v]) for v in IDS}
    base=ps["D00"]
    for v,p in ps.items():
        diff={k for k in set(p)|set(base) if p.get(k)!=base.get(k) and k!="adapter.output_dir"}
        expected_diff=set()
        if v in ("D10","D30"):expected_diff.update(("adapter.walk","adapter.post_lock_walk"))
        if v in ("D20","D30"):expected_diff.add("adapter.reference_walk_rotation_model")
        assert diff==expected_diff,(v,diff)
        assert (p["adapter.walk"],p["adapter.post_lock_walk"],p["adapter.reference_walk_rotation_model"])==expected(v)
        assert p["adapter.factor_delay_s"]==.08 and p["sensor_params.createStateEveryNthImuMeasurement"]==4
        assert p["adapter.gnss_quality_mode"]=="recovery" and p["adapter.hold_clock_mode"]=="raw_entry_trusted_exit" and p["adapter.alignment_policy"]=="hold"
        assert not p.get("adapter.vertical_weight_enabled",False)
        assert p["adapter.c1_diagnostics"] is True
def effects(z):
    return dict(tilt_local=z["D10"]-z["D00"],tilt_gravity=z["D30"]-z["D20"],gravity_default_tilt=z["D20"]-z["D00"],gravity_tight_tilt=z["D30"]-z["D10"],interaction=z["D30"]-z["D10"]-z["D20"]+z["D00"])
'''+s[end:])

def after():
    # after the original transport/startup patch (the compiled code is unchanged).
    p=Path('scripts/replay.sh')
    for old,new in [('C00','D00'),('C10','D10'),('C01','D20'),('C11','D30')]:
        replace(p,f'{old}) export ROS_DOMAIN_ID=',f'{new}) export ROS_DOMAIN_ID=')

if __name__=='__main__':
    {'before':before,'after':after}[sys.argv[1]]()
