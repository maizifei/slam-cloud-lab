"""Re-audit successful DS-4-A case receipts independently of failed sibling."""
import argparse, json
from pathlib import Path
from datasets.cli import LEGACY,read,require
from datasets.execute import verify_receipt,unique

def run(review, root, only):
    require(review["reviewed_data_only_execution"] is True and review["promotion"] is False,"unsafe review")
    rows=[]
    cases=review["plan"]["legacy_plan"]["cases"]
    for c in cases:
        if c["dataset"] not in only:continue
        d=root/("v2-p1-06-"+c["id"]+"-compact")
        rows.append(verify_receipt(c,unique(d,"bundle-manifest.json"),unique(d,"comparison.json"),read(LEGACY)))
    require(len(rows)==len(only),"missing case")
    return {"cases":rows,"all_requested_pass":True,"promotion":False,"source_review_run":52750319649}
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("review",type=Path);p.add_argument("root",type=Path);p.add_argument("out",type=Path);p.add_argument("--only",nargs="+",required=True);a=p.parse_args()
    a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(run(read(a.review),a.root,set(a.only)),indent=2)+"\n")
