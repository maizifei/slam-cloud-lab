"""Verify requested immutable archives, without consulting another branch head."""
import sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
if __name__=='__main__':
    out=Path(sys.argv[1]);out.mkdir(exist_ok=True,parents=True);lock=receipt.read(H/'ARTIFACT_LOCK.json');z={}
    for arg in sys.argv[2:]:
        name,p=arg.split('=',1);z[name]=receipt.meta(lock[name]);receipt.tree(lock[name],Path(p))
    receipt.write(out/'verified-inputs.json',z)

