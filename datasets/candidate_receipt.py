"""Common read-only receipt interface for explicitly pinned diagnostic preparation recipes."""
import argparse,json
from pathlib import Path
from datasets.cli import require,read
PINS={"fpv2":("e2d34052d1635bdd85e3ab56ee057765920c01b7","legged_transition00"),
      "mag4d":("952f537ce5113e52831050d87b30f15d50e5c0fe","library_day_fwd_03")}
def qualify(dataset, receipt, historical=None):
    pin,seq=PINS[dataset]
    if dataset=="fpv2":
        require(receipt["sequence"]==seq and receipt["payload_verified"] is True and receipt["normalization_pass"] is True and receipt["executable"] is False,"FPV2 preparation failed")
        x=receipt["conversion"]; h=historical["receipts"][seq]
        for k in ("counts","source_ordered_sha256","readback_ordered_sha256"):
            require(x[k]==h[k],"FPV2 frozen semantic parity failed: "+k)
        require(x["semantic_readback_equal"] is True,"semantic readback failed")
        counts=x["counts"]; scope="sensor-only; no evaluator reference or GNSS in bundle"
    else:
        require(receipt["source_pass"] is True and receipt["conversion_pass"] is True and receipt["promotion"] is False,"MAG4D preparation failed")
        x=receipt["conversion"]
        require(x["common_verifier_pass"] is True and x["reference_excluded"] is True and x["runner_isolation_verified"] is True,"MAG4D common bundle/isolation failed")
        require(x["calibration_verified"] is False and x["promotion"] is False,"unexpected promotion")
        counts={k:v["count"] for k,v in x["topic_inventory"].items()}
        require(counts=={"/livox/lidar":1634,"/livox/imu":32688},"MAG4D count mismatch")
        scope="candidate LIO bundle; calibration and reference independence unverified"
    return {"dataset":dataset,"sequence":seq,"snapshot":pin,"topic_counts":counts,"data_preparation_pass":True,
            "scope":scope,"promotion":False,"generic_execution":False,"algorithm_build":False}
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("dataset",choices=PINS);p.add_argument("receipt",type=Path);p.add_argument("--historical",type=Path);p.add_argument("--out",type=Path,required=True);a=p.parse_args()
    o=qualify(a.dataset,read(a.receipt),read(a.historical) if a.historical else None)
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(o,indent=2)+"\n")
