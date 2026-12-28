"""Small numeric-only point cloud and input helpers; never consume evaluator data."""
import hashlib, json
from pathlib import Path
import numpy as np

def sha(p):
    with Path(p).open('rb') as f: return hashlib.file_digest(f,'sha256').hexdigest()

def dump(p,obj):
    Path(p).parent.mkdir(parents=True,exist_ok=True)
    Path(p).write_text(json.dumps(obj, indent=2, allow_nan=False)+'\n')

def pcd(p):
    with Path(p).open('rb') as f:
        h={}
        for _ in range(40):
            a=f.readline().decode('ascii').split()
            if not a or a[0].startswith('#'):continue
            h[a[0]]=a[1:]
            if a[0]=='DATA':break
        n=len(h['FIELDS'])
        assert h['DATA']==['binary'] and h['FIELDS'] in (['x','y','z'],['x','y','z','intensity'])
        assert h['SIZE']==['4']*n and h['TYPE']==['F']*n
        b=f.read(); count=int(h['POINTS'][0])
    assert len(b)==4*n*count
    x=np.frombuffer(b,dtype='<f4').reshape(count,n)[:,:3].copy()
    assert np.isfinite(x).all()
    return x

def voxel(x,step,cap=None):
    x=np.asarray(x,dtype=np.float32).reshape(-1,3)
    if not len(x):return x
    _,i=np.unique(np.floor(x/step).astype(np.int64),axis=0,return_index=True)
    # Preserve deterministic voxel ordering rather than input-order truncation.
    x=x[i]
    if cap and len(x)>cap:x=x[np.linspace(0,len(x)-1,cap,dtype=np.int64)]
    return x

def transform(T,x):return x@T[:3,:3].T+T[:3,3]

def rigid(T):
    T=np.asarray(T,dtype=float)
    return T.shape==(4,4) and np.isfinite(T).all() and np.allclose(T[3],[0,0,0,1],atol=1e-5) and np.allclose(T[:3,:3].T@T[:3,:3],np.eye(3),atol=.02) and abs(np.linalg.det(T[:3,:3])-1)<.02
