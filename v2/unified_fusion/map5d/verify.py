import sys
from pathlib import Path
H=Path(__file__).resolve().parent;sys.path.insert(0,str(H.parent/'p3ar1'))
import receipt
def main(out,params):
    out.mkdir(parents=True,exist_ok=True);verified={}
    for spec in params:
        sub,name,path=spec.split(':',2)
        assert sub in (H.name,'map4zc','map5b_r1','map4c')
        lock=receipt.read(H.parent/sub/'ARTIFACT_LOCK.json')[name]
        verified[name]=receipt.meta(lock);receipt.tree(lock,Path(path))
    receipt.write(out/'verified.json',verified)
if __name__=='__main__':main(Path(sys.argv[1]),sys.argv[2:])
