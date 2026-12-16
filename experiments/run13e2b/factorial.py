IDS=("B00","B10","B01","B11")
DEFAULT=[.005,.005,.01,.03,.03,.05]
TIGHT_R=[.0001,.0001,.001]
TIGHT_T=[.003,.003,.005]
def expected(v):
    r=TIGHT_R if v in ("B10","B11") else DEFAULT[:3]
    t=TIGHT_T if v in ("B01","B11") else DEFAULT[3:]
    return r+DEFAULT[3:],r+t
def verify_parameters(params):
    def flat(d,p=""):
        result={}
        for k,v in d.items():
            key=p+"."+k if p else k
            if isinstance(v,dict):result.update(flat(v,key))
            else:result[key]=v
        return result
    ps={v:flat(params[v]) for v in IDS}
    base=ps["B00"]
    diffs={"B00":set(),"B10":{"adapter.walk","adapter.post_lock_walk"},"B01":{"adapter.post_lock_walk"},"B11":{"adapter.walk","adapter.post_lock_walk"}}
    for v,p in ps.items():
        diff={k for k in set(p)|set(base) if p.get(k)!=base.get(k) and k!="adapter.output_dir"}
        assert diff==diffs[v],(v,diff)
        assert (p["adapter.walk"],p["adapter.post_lock_walk"])==expected(v)
        assert p["adapter.factor_delay_s"]==.08 and p["sensor_params.createStateEveryNthImuMeasurement"]==4
        assert p["adapter.gnss_quality_mode"]=="recovery" and p["adapter.hold_clock_mode"]=="raw_entry_trusted_exit" and p["adapter.alignment_policy"]=="hold"
        assert not p.get("adapter.vertical_weight_enabled",False)
def effects(z):
    return dict(rotation_default_translation=z["B10"]-z["B00"],rotation_tight_translation=z["B11"]-z["B01"],translation_default_rotation=z["B01"]-z["B00"],translation_tight_rotation=z["B11"]-z["B10"],interaction=z["B11"]-z["B10"]-z["B01"]+z["B00"])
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
