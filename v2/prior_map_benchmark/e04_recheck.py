"""Compare an independently rescored artifact set to the durable E04 evidence."""
from pathlib import Path
import csv,json,sys,math
from e04_compact import compact
from verify_e04 import ROOT,verify
def read(p):
    with p.open() as f:return list(csv.DictReader(f))
def eq(a,b):
    if a==b:return True
    try:
        aa=json.loads(a);bb=json.loads(b)
    except (TypeError,ValueError):return False
    return approx(aa,bb)
def approx(a,b):
    if a==b:return True
    if isinstance(a,bool) or isinstance(b,bool):return False
    if isinstance(a,(float,int)) and isinstance(b,(float,int)):return math.isclose(a,b,abs_tol=1e-6,rel_tol=1e-8)
    if isinstance(a,list) and isinstance(b,list):return len(a)==len(b) and all(approx(x,y) for x,y in zip(a,b))
    if isinstance(a,dict) and isinstance(b,dict):return a.keys()==b.keys() and all(approx(a[k],b[k]) for k in a)
    return False
def main(result,frozen,out):
    verify()
    compact(result,frozen,out,ROOT/'runs.json')
    for ds in ('D01','D03','D04'):
        for f in ('events_masks.csv','episodes_masks.csv','manifest.json','receipts.json','artifacts.json'):
            assert (ROOT/ds/f).read_bytes()==(out/ds/f).read_bytes(),(ds,f)
        for f in ('native_summary.csv','events.csv','episodes.csv','witnesses.csv'):
            a=read(ROOT/ds/f);b=read(out/ds/f);assert len(a)==len(b)
            for i,(x,y) in enumerate(zip(a,b)):
                assert x.keys()==y.keys()
                for k in x:assert eq(x[k],y[k]),(ds,f,i,k,x[k],y[k])
    print('E04 independent rescore: all masks, counts and statistics agree')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
