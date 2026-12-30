"""Verified preparation evidence, distinct from discovery, accuracy and runtime admission."""
import argparse, hashlib, json
from pathlib import Path
from datasets.cli import ROOT, CATALOG, LEGACY, read, require, lookup
from datasets.execute import verify_receipt
from datasets.candidate_receipt import qualify
from datasets.asset_contract import validate as validate_asset

EVIDENCE=ROOT/"datasets/preparation/DS4"
def sha(path):
    with path.open("rb") as f:return hashlib.file_digest(f,"sha256").hexdigest()

def verify(root=EVIDENCE, historical=None):
    lock=read(root/"lock.json")
    require(lock["schema_version"]==1 and lock["promotion"] is False,"bad preparation lock")
    files=set()
    for aid,a in lock["artifacts"].items():
        for name,digest in a["members"].items():
            path=root/aid/name
            require(path.resolve().is_relative_to(root.resolve()) and path.is_file() and sha(path)==digest,"evidence hash mismatch: "+name)
            files.add(path)
    require(files==set(root.rglob("*.json"))-{root/"lock.json"},"unexpected evidence")
    pin=lock["fpv2_history"]; archived=root.parent/pin["archived"]
    require(sha(archived)==pin["sha256"],"archived historical receipt changed")
    frozen=read(archived)
    if historical is not None:require(historical==frozen,"pinned historical receipt differs from archived copy")
    def get(id,path):return read(root/str(id)/path)
    review=get(18248050830,"ds4-evidence/review.json")
    require(review["reviewed_data_only_execution"] is True and review["promotion"] is False,"unsafe review")
    prior=get(18243738308,"summary.json"); retry=get(18248050830,"ds4-evidence/summary.json")
    require(prior["all_requested_pass"] and retry["all_requested_pass"] and not prior["promotion"] and not retry["promotion"],"legacy status invalid")
    summary={(c["dataset"],c["sequence"]):c for c in prior["cases"]+retry["cases"]}
    locations={"rtk-slam":(18241501894,"data-evidence"),"msn-de":(18241636591,"data-evidence"),"i2nav-robot":(18248050830,"legacy/data-evidence")}
    rows=[]
    for c in review["plan"]["legacy_plan"]["cases"]:
        aid,sub=locations[c["dataset"]]
        result=verify_receipt(c,get(aid,sub+"/bundle-manifest.json"),get(aid,sub+"/comparison.json"),read(LEGACY))
        require(result==summary[(c["dataset"],c["sequence"])],"legacy receipt disagreement")
        rows.append(dict(result,status="verified_legacy_bundle",runtime_admission=False))
    require(len(rows)==3,"legacy case count")
    recon=get(18248050830,"ds4-evidence/reconciliation.json")
    require(recon["reconciled"] is True and recon["expected"]==read(LEGACY)["datasets"]["i2nav-robot"]["sequences"]["building00"]["payload_lock"],"i2nav reconciliation mismatch")
    require(all(recon["observed"][k]==v for k,v in recon["expected"].items() if k!="contract.json") and recon["canonical_contract_sha256"]==recon["expected"]["contract.json"],"i2nav payload drift")
    for ds,aid,path in [("fpv2",18245821718,"pinned/c6-evidence/qualification.json"),("mag4d",18244838037,"pinned/ds4-evidence/qualification.json")]:
        s=get(aid,"ds4-evidence/summary.json");q=get(aid,path)
        require(qualify(ds,q,frozen)==s,"candidate receipt disagreement")
        rows.append(dict(s,status="verified_sensor_only" if ds=="fpv2" else "verified_candidate_bundle",runtime_admission=False))
    asset=get(18245640416,"asset-receipt.json")
    require(validate_asset(asset["manifest"])==asset["view"] and asset["verified_roles"]==["map","reference"] and asset["query_previous_receipt_only"] is True and asset["registration_ready"] is False,"map receipt disagreement")
    return {"schema_version":1,"source_run":lock["run"],"cases":rows,"map_asset":asset,
            "verified_datasets":len({r["dataset"] for r in rows}),"fpv2_historical_rechecked":True,"fpv2_external_pin_compared":historical is not None,
            "generic_execution":False,"promotion":False}
def verify_all(historical=None):
    """Unified verified preparation view, including actual DS5 consumer receipts."""
    from datasets.preparation_ds5 import verify as verify_ds5
    previous=verify(historical=historical)
    return verify_ds5(previous)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("action",choices=("list","resolve","verify","verify-all"))
    p.add_argument("--dataset");p.add_argument("--sequence");p.add_argument("--fpv2-history",type=Path)
    a=p.parse_args(); historical=read(a.fpv2_history) if a.fpv2_history else None
    r=verify(historical=historical) if a.action=="verify" else verify_all(historical=historical)
    if a.action=="resolve":
        d,s=lookup(read(CATALOG),a.dataset,a.sequence)
        matches=[c for c in r["cases"] if (c["dataset"],c["sequence"])==(d["id"],s["id"])]
        require(len(matches)==1,"no verified preparation receipt for this sequence");r=matches[0]
    elif a.action=="list":r=r["cases"]
    print(json.dumps(r,indent=2))
if __name__=="__main__":main()

