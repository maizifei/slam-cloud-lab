#!/usr/bin/env python3
"""Audit saved D vs C before rerunning anything; no truth-assisted initialization."""
import pathlib,json,re
import numpy as np
C=pathlib.Path("baseline_c/run14c"); D=pathlib.Path("baseline_d/run14d"); O=pathlib.Path("evidence/run14dr1")
O.mkdir(parents=True,exist_ok=True)
def load(p):
    a=np.loadtxt(p,ndmin=2)
    assert a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0),p
    return a
def stats(a):
    delta=np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1)
    return dict(samples=len(a),start=float(a[0,0]),end=float(a[-1,0]),first_pose=a[0,1:].tolist(),last_pose=a[-1,1:].tolist(),path_m=float(delta.sum()),max_step_m=float(delta.max()),max_norm_m=float(np.linalg.norm(a[:,1:4],axis=1).max()))
def compare(a,b):
    i=np.clip(np.searchsorted(b[:,0],a[:,0]),1,len(b)-1)
    i=np.where(abs(b[i,0]-a[:,0])<abs(b[i-1,0]-a[:,0]),i,i-1)
    ok=abs(a[:,0]-b[i,0])<=.07
    aa=a[ok];bb=b[i[ok]];err=np.linalg.norm(aa[:,1:4]-bb[:,1:4],axis=1)
    first={}
    for th in [.1,.5,1,5,10,100,1000]:
        j=np.flatnonzero(err>th)
        if len(j):
            k=j[0];first[str(th)]=dict(timestamp=float(aa[k,0]),relative_to_first_s=float(aa[k,0]-a[0,0]),error_m=float(err[k]),a_pose=aa[k,1:].tolist(),b_pose=bb[k,1:].tolist())
    return dict(pairs=int(ok.sum()),rmse_m=float(np.sqrt(np.mean(err**2))),median_m=float(np.median(err)),first_crossings=first)
def init_lines(p):
    if not p.exists(): return []
    return [x for x in p.read_text(errors="replace").splitlines() if re.search(r'ICP|NDT|init|gravity',x,re.I)][:60]
if __name__=="__main__":
    c=load(C/"localization_imu.tum");d=load(D/"localization_imu.tum");h=load(D/"hf/hf_local.tum")
    received=load(D/"hf/lio_local.tum")
    r=dict(c=stats(c),d=stats(d),hf=stats(h),d_received=stats(received),d_vs_c=compare(d,c),d_received_vs_d=compare(received,d),hf_vs_d=compare(h,d),c_init=init_lines(C/"localization.log"),d_init=init_lines(D/"localization.log"))
    (O/"historical_d_audit.json").write_text(json.dumps(r,indent=2)+"\n");print(json.dumps(r,indent=2))
