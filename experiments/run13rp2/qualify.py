#!/usr/bin/env python3
"""Qualification of Campus comparisons, independent of parameter outcome."""
import json,sys,hashlib
from pathlib import Path
import numpy as np
SEQ=sys.argv[1]
E=Path("evidence/run13e2c");B=Path("evidence/run13b");P=Path("historical_campus")
ids=("C00","C10","C01","C11")
def load(p):return json.loads(Path(p).read_text())
def save(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+"\n")
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
if sys.argv[2]=="prepare":
    a=load(B/"input_audit.json"); old=load(P/"run13b/input_audit.json")
    assert a==old,"historical conversion contract changed"
    counts={"06_1128_outdoor_campus":(125822,6291,373),"07_1128_outdoor_campus":(118266,5913,346)}[SEQ]
    w=a["written"];assert tuple(w[k] for k in ("/livox/imu","/livox/lidar","/byh_uav/ZEDF9P"))==counts
    save(B/"receipt_conversion.json",{"written":{"/livox/imu":counts[0],"/livox/lidar":counts[1],"/gnss/fix":counts[2]}})
elif sys.argv[2]=="reference":
    m=load(E/"paired_metrics.json"); ev=load("evidence/run13b2/evaluation.json")
    assert m["reference_supported"] and m["all_integrity_pass"]
    chosen=ev["candidate_ranking"][0]
    assert (chosen["axis"],chosen["point"],chosen["quaternion"])==("ENU","antenna","none")
    assert load(B/"sensor_delivery_audit.json")["all_pass"]
    assert load(E/"association_audit.json")["strict_pass"]
    assert load(E/"explicit_gate_audit.json")["all_pass"]
    if SEQ.startswith("06_"):
        old=load(P/"run13e2c/paired_metrics.json")
        oldcsv=P/"run13e2c/C00_common_errors.csv";oldorigin=P/"run13b/C00/enu_origin.json"
        assert (m["common_ref_n"],m["common_fixed_n"])==(582,326)
        for name in ("imu","lidar","gnss"):
            assert sha(B/f"{name}_expected_ns.txt")==sha(Path("strict_campus06/run13e2dc")/f"{name}_expected_ns.txt")
    else:
        old=load(P/"run13c5/paired_metrics.json")
        oldcsv=P/"run13c5/R5_common_errors.csv";oldorigin=P/"run13b/R5/enu_origin.json"
    assert np.allclose(load(oldorigin),ev["gnss_origin"],atol=1e-8,rtol=0)
    assert abs(m["reference_rtk_holdout_rmse_m"]-old["reference_rtk_holdout_rmse_m"])<=1e-7
    a=np.loadtxt(oldcsv,delimiter=",",skiprows=1); z=np.loadtxt(E/"C00_common_errors.csv",delimiter=",",skiprows=1)
    common,ia,iz=np.intersect1d(a[:,0],z[:,0],return_indices=True)
    assert len(common)>=.98*min(len(a),len(z)) and np.allclose(a[ia,4:7],z[iz,4:7],atol=1e-7,rtol=0)
    hashes={v:sha(B/v/"lio_local.tum") for v in ids}
    save(E/"rp2_integrity.json",dict(all_pass=True,sequence=SEQ,reference_scope="conditional ENU antenna; not independent truth",common_reference_overlap=len(common),previous_n=len(a),new_n=len(z),reference_rtk_holdout_rmse_m=m["reference_rtk_holdout_rmse_m"],paired_lio_hashes=hashes,paired_lio_byte_identical=len(set(hashes.values()))==1))
else:raise ValueError(sys.argv[2])
