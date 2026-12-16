import re
IDS=("A00","A10","A01","A11")
def verify_parameters(params):
    def flat(d,p=""):
        result={}
        for k,v in d.items():
            key=p+"."+k if p else k
            if isinstance(v,dict):result.update(flat(v,key))
            else:result[key]=v
        return result
    ps={v:flat(params[v]) for v in IDS}
    base=ps["A00"]
    expected={"A00":set(),"A10":{"adapter.walk","adapter.post_lock_walk"},"A01":{"adapter.vertical_weight_enabled","adapter.allow_phase_vertical_combination"},"A11":{"adapter.walk","adapter.post_lock_walk","adapter.vertical_weight_enabled","adapter.allow_phase_vertical_combination"}}
    for v,p in ps.items():
        diff={k for k in set(p)|set(base) if p.get(k)!=base.get(k) and k!="adapter.output_dir"}
        assert diff==expected[v],(v,diff)
        assert p["adapter.gnss_quality_mode"]=="recovery" and p["adapter.hold_clock_mode"]=="raw_entry_trusted_exit" and p["adapter.alignment_policy"]=="hold"
        if v in ("A10","A11"):
            assert p["adapter.walk"]==[.0001,.0001,.001,.03,.03,.05]
            assert p["adapter.post_lock_walk"]==[.0001,.0001,.001,.003,.003,.005]
        if v in ("A01","A11"):assert p["adapter.vertical_weight_enabled"] is True
        else:assert not p.get("adapter.vertical_weight_enabled",False)
def effects(z):
    return dict(walk_without_vertical=z["A10"]-z["A00"],walk_with_vertical=z["A11"]-z["A01"],vertical_default_walk=z["A01"]-z["A00"],vertical_tight_walk=z["A11"]-z["A10"],interaction=z["A11"]-z["A10"]-z["A01"]+z["A00"])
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
