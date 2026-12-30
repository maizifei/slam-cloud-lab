"""DS-4-A-R1: exact frozen payload parity; one observed binary64 serialization difference only."""
import argparse, hashlib, json, math
from pathlib import Path
from datasets.cli import ROOT, LEGACY, read, require

FROZEN = ROOT / "datasets/evidence/2026-12-19/i2nav-prepare/contract.json"
def sha(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f,"sha256").hexdigest()

def reconcile(root, frozen, lock, evidence):
    expected=read(frozen); actual=read(root/"contract.json")
    own=read(root/"sha256.json")
    hashes={k:sha(root/k) for k in lock}
    result={"expected":lock,"observed":hashes,"contract_observed":actual,"contract_expected":expected,
            "promotion":False,"reconciled":False}
    evidence.parent.mkdir(parents=True,exist_ok=True)
    def save(): evidence.write_text(json.dumps(result,indent=2)+"\n")
    save()
    require(sha(frozen)==lock["contract.json"],"frozen contract bytes changed")
    for k,h in own.items():
        p=root/k
        require(p.resolve().is_relative_to(root.resolve()) and p.is_file() and sha(p)==h,"self hash mismatch: "+k)
    require(all(hashes[k]==h for k,h in lock.items() if k!="contract.json"),"frozen bag or truth payload differs")
    a=actual["gnss_lever_I_m"][1]; b=expected["gnss_lever_I_m"][1]
    require(a==b or (a==0.047601323343888495 and b==0.04760132334388849 and abs(a-b)==math.ulp(b)),
            "unreviewed lever difference")
    actual["gnss_lever_I_m"][1]=b
    require(actual==expected,"unexpected contract field change")
    (root/"contract.json").write_bytes(frozen.read_bytes())
    own["contract.json"]=sha(root/"contract.json")
    (root/"sha256.json").write_text(json.dumps(own,indent=2)+"\n")
    result.update(reconciled=True,observed_lever_y=a,canonical_lever_y=b,canonical_contract_sha256=own["contract.json"])
    save()

if __name__=="__main__":
    p=argparse.ArgumentParser(); p.add_argument("root",type=Path);p.add_argument("evidence",type=Path);a=p.parse_args()
    lock=read(LEGACY)["datasets"]["i2nav-robot"]["sequences"]["building00"]["payload_lock"]
    reconcile(a.root,FROZEN,lock,a.evidence)
