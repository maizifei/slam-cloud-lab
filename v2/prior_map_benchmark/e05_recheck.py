"""Compare independent E05 rescoring to committed masks and summaries."""
from pathlib import Path
import sys,csv
from e05_compact import main as compact
from e04_recheck import eq
from verify_e05 import ROOT,verify
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def main(result,native,out):
    verify();compact(result,native,out,ROOT/'runs.json')
    for ds in ('D03','D04'):
        for name in ('masks.csv','receipts.json'):
            assert (ROOT/ds/name).read_bytes()==(out/ds/name).read_bytes(),(ds,name)
        for name in ('summary.csv','pairwise.csv','witnesses.csv'):
            a=rows(ROOT/ds/name);b=rows(out/ds/name);assert len(a)==len(b)
            for i,(x,y) in enumerate(zip(a,b)):
                assert x.keys()==y.keys()
                for k in x:assert eq(x[k],y[k]),(ds,name,i,k,x[k],y[k])
    print('E05 independent artifact rescore: all masks and counts agree')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
