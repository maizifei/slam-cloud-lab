from pathlib import Path
import sys
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
def lock(name,path):
 p=R.read(H/'INPUT_LOCK.json')[name];R.meta(p);R.tree(p,path)
