"""Verify exact extracted artifact trees; metadata read through GitHub API."""
import sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
def verify(out,args):
    out.mkdir(parents=True,exist_ok=True)
    lock=receipt.read(H/'ARTIFACT_LOCK.json');z={}
    for a in args:
        n,p=a.split('=',1);z[n]=receipt.meta(lock[n]);receipt.tree(lock[n],Path(p))
    receipt.write(out/'verified-inputs.json',z)
if __name__=='__main__':verify(Path(sys.argv[1]),sys.argv[2:])













