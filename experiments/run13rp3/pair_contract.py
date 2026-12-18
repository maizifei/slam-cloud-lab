IDS=("P00","P01")
def verify_parameters(params):
    def flat(d,p=""):
        a={}
        for k,v in d.items():
            key=p+"."+k if p else k
            if isinstance(v,dict):a.update(flat(v,key))
            else:a[key]=v
        return a
    ps={v:flat(params[v]) for v in IDS}
    b,c=ps["P00"],ps["P01"]
    diff={k for k in set(b)|set(c) if b.get(k)!=c.get(k) and k!="adapter.output_dir"}
    assert diff=={"adapter.recovery_residual_floor"},diff
    for v,p in ps.items():
        assert p["adapter.recovery_residual_floor"]==(v=="P01")
        assert p["adapter.walk"]==p["adapter.post_lock_walk"]==[.005,.005,.001,.03,.03,.05]
        assert p["adapter.factor_delay_s"]==.08 and p["sensor_params.createStateEveryNthImuMeasurement"]==4
        assert p["adapter.gnss_quality_mode"]=="recovery" and p["adapter.hold_clock_mode"]=="raw_entry_trusted_exit" and p["adapter.alignment_policy"]=="hold"
        assert not p.get("adapter.vertical_weight_enabled",False) and p["adapter.c1_diagnostics"]
        assert p.get("adapter.reference_walk_rotation_model","local_diagonal")=="local_diagonal"
def effects(z):
    return {"extended_floor_minus_control":z["P01"]-z["P00"]}
