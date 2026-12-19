#!/usr/bin/env python3
"""Fail closed on registry drift; can verify an actual pinned checkout for each dataset."""
import argparse, json, pathlib, re, subprocess
P=pathlib.Path(__file__).resolve().parent
R=P.parent
data=json.loads((P/"registry.json").read_text())
def check():
    assert data["schema_version"]==1
    assert {d["id"] for d in data["datasets"]}=={"rtk-slam","msn-de","i2nav-robot"}
    sha=re.compile("[a-f0-9]{40}")
    for d in data["datasets"]:
        assert sha.fullmatch(d["snapshot"])
        assert d["paths"] and d["evidence_run"]>0 and d["gnss_hz"] in (1,10)
        assert all(not pathlib.PurePosixPath(p).is_absolute() and ".." not in pathlib.PurePosixPath(p).parts for p in d["paths"])
        w=(R/d["workflow"]).read_text()
        assert "workflow_call:" in w and d["snapshot"] in w
        assert not re.search(r"run-id:\s*[0-9]",w), "expired-artifact dependency"
        assert all(d["snapshot"] in x or "${{ github.sha }}" in x for x in re.findall(r"actions/checkout@v4\n\s+with:\n[^\n]+",w))
        assert d["workflow"] in (R/".github/workflows/benchmark-three-datasets.yml").read_text()
        print(d["id"],d["snapshot"],d["workflow"])
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--dataset");parser.add_argument("--checkout",type=pathlib.Path)
    args=parser.parse_args()
    check()
    if args.dataset:
        d=next(x for x in data["datasets"] if x["id"]==args.dataset)
        assert args.checkout
        assert subprocess.check_output(["git","-C",str(args.checkout),"rev-parse","HEAD"],text=True).strip()==d["snapshot"]
        for p in [d["history_workflow"],*d["paths"]]:
            assert (args.checkout/p).is_file(),p
        print("Pinned checkout and required code paths verified")
if __name__=="__main__":main()
