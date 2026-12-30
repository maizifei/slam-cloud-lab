"""Immutable artifact receipt and independent, bounded epoch interpolation."""
import json,sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
read,write,sha=receipt.read,receipt.write,receipt.sha
def verify(out,args):
    out.mkdir(parents=True,exist_ok=True);lock=read(Path(__file__).parent/'ARTIFACT_LOCK.json');z={}
    for arg in args:
        n,p=arg.split('=',1);z[n]=receipt.meta(lock[n]);receipt.tree(lock[n],Path(p))
    write(out/'verified-inputs.json',z)
def lines(p):return [json.loads(x) for x in p.open()]
def pose(v):
    a=np.array(v,float);assert a.shape==(7,) and np.isfinite(a).all() and abs(np.linalg.norm(a[3:])-1)<.002
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(a[3:]).as_matrix();T[:3,3]=a[:3];return T
def delta(a,b):
    return dict(m=float(np.linalg.norm(a[:3,3]-b[:3,3])),deg=float(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude()*180/np.pi))
def stats(a):
    if not len(a):return None
    x=np.array(a,float);assert np.isfinite(x).all()
    return dict(n=len(x),median=float(np.median(x)),p95=float(np.quantile(x,.95)),max=float(x.max()),rms=float(np.sqrt(np.mean(x*x))))
class Tape:
    def __init__(self,t,v):
        self.t=np.array(t,np.int64);self.v=np.array(v,float);assert len(self.t)==len(self.v) and len(self.t)>1 and np.all(np.diff(self.t)>0) and np.isfinite(self.v).all()
    def at(self,t,limit):
        i=int(np.searchsorted(self.t,t))
        if i<len(self.t) and self.t[i]==t:return pose(self.v[i]),0
        if i==0 or i==len(self.t) or self.t[i]-self.t[i-1]>limit:return None,None
        w=float((t-self.t[i-1])/(self.t[i]-self.t[i-1]));A=np.eye(4)
        A[:3,:3]=Slerp([0.,1.],Rotation.from_quat(self.v[i-1:i+1,3:]))([w]).as_matrix()[0]
        A[:3,3]=(1-w)*self.v[i-1,:3]+w*self.v[i,:3]
        return A,int(self.t[i]-self.t[i-1])
def reference(root,ds):
    m=read(root/'manifest.json');assert m['dataset']==ds and sha(root/'reference.csv')==m['reference_sha256']
    rr=list(csv.DictReader((root/'reference.csv').open()));return Tape([int(x['stamp_ns']) for x in rr],[[float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')] for x in rr])
def hf_tape(root):
    a=np.loadtxt(root/'arm/run/hf_local.tum');assert a.ndim==2 and a.shape[1]==8
    return Tape(np.rint(a[:,0]*1e9).astype(np.int64),a[:,1:])
def E():
    T=np.eye(4);T[:3,3]=[-.011,-.02329,.04412];return T
if __name__=='__main__':
    assert sys.argv[1]=='verify';verify(Path(sys.argv[2]),sys.argv[3:])
