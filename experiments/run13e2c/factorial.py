IDS=("C00","C10","C01","C11")
DEFAULT=[.005,.005,.01,.03,.03,.05]
def expected(v):
    rp=[.0001,.0001] if v in ("C10","C11") else DEFAULT[:2]
    yaw=[.001] if v in ("C01","C11") else DEFAULT[2:3]
    walk=rp+yaw+DEFAULT[3:]
    return walk,walk
def verify_parameters(params):
    def flat(d,p=""):
        result={}
        for k,v in d.items():
            key=p+"."+k if p else k
            if isinstance(v,dict):result.update(flat(v,key))
            else:result[key]=v
        return result
    ps={v:flat(params[v]) for v in IDS}
    base=ps["C00"]
    for v,p in ps.items():
        diff={k for k in set(p)|set(base) if p.get(k)!=base.get(k) and k!="adapter.output_dir"}
        assert diff==(set() if v=="C00" else {"adapter.walk","adapter.post_lock_walk"}),(v,diff)
        assert (p["adapter.walk"],p["adapter.post_lock_walk"])==expected(v)
        assert p["adapter.factor_delay_s"]==.08 and p["sensor_params.createStateEveryNthImuMeasurement"]==4
        assert p["adapter.gnss_quality_mode"]=="recovery" and p["adapter.hold_clock_mode"]=="raw_entry_trusted_exit" and p["adapter.alignment_policy"]=="hold"
        assert not p.get("adapter.vertical_weight_enabled",False)
        assert p["adapter.c1_diagnostics"] is True
def effects(z):
    return dict(tilt_default_yaw=z["C10"]-z["C00"],tilt_tight_yaw=z["C11"]-z["C01"],yaw_default_tilt=z["C01"]-z["C00"],yaw_tight_tilt=z["C11"]-z["C10"],interaction=z["C11"]-z["C10"]-z["C01"]+z["C00"])
def factor_counts(d):
    counts={"buffered":0,"rejects":0,"by_factor":{},"rejected_events":[]}
    for line in (d/"hf.log").open():
        if "HF_DIAG_FACTOR," not in line:continue
        fields=line.strip().split("HF_DIAG_FACTOR,",1)[1].split(",")
        if len(fields)<5:continue
        factor,stamp,status=fields[:3]
        per=counts["by_factor"].setdefault(factor,{"buffered":0,"association_rejected":0,"buffer_rejected":0})
        if status=="buffered":
            counts["buffered"]+=1;per[status]+=1
        elif status in ("association_rejected","buffer_rejected"):
            counts["rejects"]+=1;per[status]+=1
            counts["rejected_events"].append(dict(factor=factor,stamp=stamp,status=status,details=fields[3:]))
    assert counts["buffered"]>0,d
    return counts
