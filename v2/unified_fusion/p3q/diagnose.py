#!/usr/bin/env python3
"""No-fit decomposition of archived HF local/odom and world correction."""
import json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'p2e_c2'))
from review import tree,LOCK,rows,write

def stat(x):
    return {k:float(v) for k,v in [('max',np.max(x)),('p95',np.percentile(x,95)),('p99',np.percentile(x,99)),('rms',np.sqrt(np.mean(x*x)))]}
def load(p):
    a=np.loadtxt(p);assert a.ndim==2 and a.shape[1]==8 and len(a)>2 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    assert np.max(np.abs(np.linalg.norm(a[:,4:],axis=1)-1))<1e-6
    return a,Rotation.from_quat(a[:,4:])
def one(p,seq,inv):
    w,rw=load(p/'hf_local.tum');o,ro=load(p/'hf_odom.tum');c,rc=load(p/'hf_world_odom.tum')
    assert np.array_equal(w[:,0],o[:,0]) and np.array_equal(w[:,0],c[:,0])
    composed=rc.apply(o[:,1:4])+c[:,1:4]
    closure=np.linalg.norm(w[:,1:4]-composed,axis=1);angle=(rw.inv()*rc*ro).magnitude()
    assert np.max(closure)<1e-5 and np.max(angle)<1e-6,(seq,float(closure.max()),float(angle.max()))
    past_world=rc[:-1].apply(o[1:,1:4])+c[:-1,1:4]
    correction=np.linalg.norm(w[1:,1:4]-past_world,axis=1)
    odom=np.linalg.norm(np.diff(o[:,1:4],axis=0),axis=1)
    world=np.linalg.norm(np.diff(w[:,1:4],axis=0),axis=1)
    rotation=(rc[:-1].inv()*rc[1:]).magnitude()*180/np.pi
    q=rows(p/'gnss_quality.csv');e=rows(p/'events.csv')
    i=int(np.argmax(correction));t=float(w[i+1,0])
    near=lambda a:[v for v in a if abs(float(v['timestamp'])-t)<=1]
    return dict(sequence=seq,invocation=inv,samples=len(w),closure_m=stat(closure),closure_rotation_rad=stat(angle),
                correction_m=stat(correction),correction_rotation_deg=stat(rotation),odom_step_m=stat(odom),world_step_m=stat(world),
                peak=dict(epoch=t,elapsed_s=t-float(w[0,0]),dt_s=float(w[i+1,0]-w[i,0]),correction_m=float(correction[i]),odom_step_m=float(odom[i]),world_step_m=float(world[i]),correction_rotation_deg=float(rotation[i]),nearby_gnss=near(q),nearby_events=near(e)))
def main(kind,out):
    a=[]
    for seq,info in LOCK.items():
        if info['group']!=kind:continue
        p=tree(seq)
        ps=[p/'evidence/i2nav-b2'] if kind=='i2nav' else ([p/'repeats'/str(i)/'native/C00' for i in (1,2,3)] if seq=='07_1128_outdoor_campus' else [p/'native/C00'])
        for i,x in enumerate(ps,1):
            r=one(x,seq,i);r['source_artifact']=info['artifact'];a.append(r)
            print(seq,i,r['peak']['correction_m'],r['peak']['odom_step_m'],flush=True)
    assert len(a)==(8 if kind=='i2nav' else 11)
    write(out,dict(stage='P3-Q',group=kind,fit=False,diagnostic_only=True,causality_claim=False,cases=a))
if __name__=='__main__':main(*sys.argv[1:])
