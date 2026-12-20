#!/usr/bin/env python3
"""Compare Campus07 repetitions without changing estimator, weights or replay inputs."""
import csv, hashlib, json, math, sys
from collections import Counter, defaultdict
from pathlib import Path

CASES=("C00","C10","C01","C11")
FILES={
 "gnss_quality.csv":("timestamp",{"accepted":0,"reason":0,"state":0,"residual_m":.01,"nis_proxy":.05,"sigma_scale":.001,"cov_age_s":.001,"bridge_error_m":.01,"relative_error_m":.01}),
 "c1_gnss_pairs.csv":("timestamp",{"reason":0,"quality_accept":0,"submitted":0,"normal_trusted":0,"process_t":.001,"lio_age":.001,"hx":.01,"hy":.01,"hz":.01,"sx":.001,"sy":.001,"sz":.001}),
 "hold_decisions.csv":("timestamp",{"hold":0,"last_submitted":.001,"last_quality_trusted":.001,"force_keyframe_request":0}),
 "reference_alignment.csv":("timestamp",{"report_timestamp":.001,"tx":.01,"ty":.01,"tz":.01,"qx":.001,"qy":.001,"qz":.001,"qw":.001}),
 "optimized_state.csv":("timestamp",{"report_timestamp":.001,"bax":.001,"bay":.001,"baz":.001,"bgx":.0001,"bgy":.0001,"bgz":.0001})
}
def unique(root,name,parent=None):
    matches=[p for p in root.rglob(name) if parent is None or p.parent.name==parent]
    if len(matches)!=1: raise ValueError(f"{root}: {name}/{parent}: {len(matches)} matches")
    return matches[0]
def load(root,name):return json.loads(unique(root,name).read_text())
def sha(p):
    with p.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()
def key(x):return round(float(x)*1e6)
def rows(p,timestamp):
    result=defaultdict(list)
    with p.open(newline="") as f:
        for r in csv.DictReader(f):
            if r.get(timestamp) is None: raise ValueError(f"missing timestamp in {p}")
            result[key(r[timestamp])].append(r)
    return result
def changed(a,b,tol):
    if a is None or b is None:return a!=b
    try:
        x,y=float(a),float(b)
        if math.isnan(x) and math.isnan(y):return False
        if not math.isfinite(x) or not math.isfinite(y):return x!=y
        return abs(x-y)>tol
    except (TypeError,ValueError): return str(a)!=str(b)
def compare_rows(left,right,fields):
    common=sorted(set(left)&set(right))
    diffs=Counter(); first={}; max_abs={}
    for t in common:
        if len(left[t])!=len(right[t]):
            diffs["multiplicity"]+=1
            first.setdefault("multiplicity",{"t":t/1e6,"a":len(left[t]),"b":len(right[t])})
        for i,(a,b) in enumerate(zip(left[t],right[t])):
            for field,tol in fields.items():
                x,y=a.get(field),b.get(field)
                if changed(x,y,tol):
                    diffs[field]+=1
                    first.setdefault(field,{"t":t/1e6,"occurrence":i,"a":x,"b":y})
                try:
                    d=abs(float(x)-float(y))
                    if math.isfinite(d):max_abs[field]=max(max_abs.get(field,0),d)
                except (TypeError,ValueError):pass
    missing=sorted(set(left)-set(right));added=sorted(set(right)-set(left))
    return {"a_timestamps":len(left),"b_timestamps":len(right),"common":len(common),"a_only":len(missing),"b_only":len(added),"first_a_only_s":missing[0]/1e6 if missing else None,"first_b_only_s":added[0]/1e6 if added else None,"changed_counts":dict(diffs),"first_difference":first,"max_abs":max_abs}
def assoc(p):
    out=defaultdict(lambda:defaultdict(list))
    for line in p.read_text(errors="replace").splitlines():
        if "HF_E2BR_ASSOC," not in line:continue
        a=line.split("HF_E2BR_ASSOC,",1)[1].strip().split(",")
        if len(a)!=6:raise ValueError(a)
        factor,t,k,dt,g,ok=a
        out[factor][key(t)].append({"key":k,"dt":dt,"gate":g,"ok":ok})
    return out
def quality_counts(p):
    with p.open(newline="") as f:return dict(Counter(r["reason"] for r in csv.DictReader(f)))
def run_summary(root):
    m=load(root,"paired_metrics.json");receipt=load(root,"sensor_delivery_audit.json");audit=load(root,"association_input.json")
    assert m["all_integrity_pass"] and receipt["all_pass"],root
    g=load(root,"explicit_gate_audit.json");assert g["all_pass"]
    gap=max(m["gaps"],key=lambda x:x["interfix_s"]);assert abs(gap["interfix_s"]-178)<1e-3
    assert m["common_ref_n"]==560 and m["common_fixed_n"]==326
    return {"reference_n":m["common_ref_n"],"reference_holdout_rmse_m":m["reference_rtk_holdout_rmse_m"],"receipt_expected":receipt["expected"],"logical_sha256":audit.get("logical_sha256"),"gap_s":gap["interfix_s"],"cases":{k:{"rmse":m["variants"][k]["common_reference"],"summary":m["variants"][k]["summary"],"lio_vs_c00":m["variants"][k]["lio_replay_vs_C00"],"lio_sha256":sha(unique(root,"lio_local.tum",k)),"world_step":m["variants"][k]["global_jump"],"gap":gap["variants"][k],"quality_reasons":quality_counts(unique(root,"gnss_quality.csv",k))} for k in CASES}}
def pair(a,b):
    out={}
    for k in CASES:
        rec={}
        for name,(time,fields) in FILES.items():
            try:
                p,q=unique(a,name,k),unique(b,name,k)
                rec[name]=compare_rows(rows(p,time),rows(q,time),fields)
            except (OSError,ValueError,KeyError) as e:rec[name]={"unavailable":str(e)}
        try:
            aa,bb=assoc(unique(a,"hf.log",k)),assoc(unique(b,"hf.log",k))
            rec["association"]={f:compare_rows(aa.get(f,{}),bb.get(f,{}),{"key":1e-6,"dt":1e-6,"ok":0}) for f in sorted(set(aa)|set(bb))}
        except (OSError,ValueError,KeyError) as e:rec["association"]={"unavailable":str(e)}
        out[k]=rec
    return out
def selftest():
    a={10:[{"reason":"ramp","nis":"2"}]};b={10:[{"reason":"recovered","nis":"2.001"}],20:[]}
    c=compare_rows(a,b,{"reason":0,"nis":.05})
    assert c["changed_counts"]=={"reason":1} and c["b_only"]==1
    assert changed("nan","1",0) and not changed("nan","nan",0)
    print("B1 diagnostic self-test PASS")
def main(root,out):
    required=("b1-campus07-r1","b1-campus07-r2")
    names=required+("run-a","rp2")
    summaries={};errors={}
    for n in names:
        try:summaries[n]=run_summary(root/n)
        except (OSError,ValueError,KeyError,AssertionError) as e:errors[n]=f"{type(e).__name__}: {e}"
    pairs={}
    for n,m in [(required[0],required[1]),("run-a",required[0]),("run-a",required[1]),("rp2",required[0]),("rp2",required[1])]:
        if n in summaries and m in summaries:pairs[n+"__"+m]=pair(root/n,root/m)
    ready=all(n in summaries for n in required)
    data_equal=ready and summaries[required[0]]["receipt_expected"]==summaries[required[1]]["receipt_expected"] and summaries[required[0]]["logical_sha256"] is not None and summaries[required[0]]["logical_sha256"]==summaries[required[1]]["logical_sha256"]
    report={"experiment":"Benchmark-3D-v1-B1","scope":"unmodified Campus07 native 1Hz four-case matrix; two independent repeats; no tuning","runs":summaries,"unavailable":errors,"fresh_input_exact":data_equal,"pair_diagnostics":pairs}
    out.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print(json.dumps({"runs":{n:{k:{"rmse_3d":v["rmse"]["rmse_3d"],"world_step":v["world_step"]["max_m"],"gnss_submitted":v["summary"]["gnss_submitted"]} for k,v in s["cases"].items()} for n,s in summaries.items()},"unavailable":errors,"fresh_input_exact":data_equal,"C10_first_differences":{n:{k:v.get("first_difference",v.get("unavailable")) for k,v in d["C10"].items() if k!="association"} for n,d in pairs.items()}},indent=2))
    if not ready or not data_equal:raise SystemExit("Fresh repeated inputs/provenance not qualified; do not infer algorithm effects.")
if __name__=="__main__":
    if sys.argv[1]=="selftest":selftest()
    else:main(*map(Path,sys.argv[1:]))
