#!/usr/bin/env python3
"""Origin-invariant correction at base_center, and actual acceptance/delay evidence."""
import csv,json,sys
from collections import Counter
from pathlib import Path
import numpy as np
p,ev,seq=Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3]
m=json.loads((p/'run9_metrics.json').read_text())
def load(f):
    a=np.loadtxt(p/f,ndmin=2)
    assert np.isfinite(a).all() and a.shape[1]==8,f
    return a
def rotations(q):
    q=q/np.linalg.norm(q,axis=1,keepdims=True)
    x,y,z,w=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)
a=load('hf_world_odom.tum');o=load('hf_odom.tum');w=load('hf_local.tum')
assert np.array_equal(a[:,0],o[:,0]) and np.array_equal(a[:,0],w[:,0])
R=rotations(a[:,4:8]);Ro=rotations(o[:,4:8])
def apply(r,p):return np.einsum('nij,nj->ni',r,p)
assert np.max(np.linalg.norm(apply(R,o[:,1:4])+a[:,1:4]-w[:,1:4],axis=1))<1e-4,'inconsistent frame transforms'
# Fixed current local antenna/base position, no robot-motion component.
import yaml
params=yaml.safe_load((p/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
base=np.asarray(params['base'],float)
pos=o[:,1:4]+Ro@base
d=apply(R[1:]-R[:-1],pos[1:])+np.diff(a[:,1:4],axis=0)
angle=np.degrees(np.arccos(np.clip((np.einsum('nij,nij->n',R[1:],R[:-1])-1)/2,-1,1)))
t0=float(np.loadtxt(ev/'data'/seq/'rtk.txt')[0,0]); t=a[1:,0]-t0
online=load('traj_online.txt')
mask=t>=online[0,0]-t0
def stats(vals,sel):
    v=np.asarray(vals)[sel]
    if len(v)==0:return {'n':0,'max':None,'p95':None}
    return {'n':len(v),'max':float(v.max()),'p95':float(np.percentile(v,95))}
def window(start,end):
    k=mask&(t>=start)&(t<=end)
    return {'position_m':stats(np.linalg.norm(d,axis=1),k),'rotation_deg':stats(angle,k)}
rows=list(csv.DictReader((p/'gnss_quality.csv').open())) if (p/'gnss_quality.csv').exists() else []
accepted=np.array([float(r['timestamp'])-t0 for r in csv.DictReader((p/'events.csv').open()) if r['event']=='gnss_submitted'])
trusted=np.array([float(r['timestamp'])-t0 for r in rows if r['state']=='trusted' and r['accepted']=='1']) if rows else accepted
def count(rows):return dict(Counter(r['reason'] for r in rows))
quality={'rows':len(rows),'reason_counts':count(rows),'cov_valid':sum(r['cov_valid']=='1' for r in rows),'accepted':sum(r['accepted']=='1' for r in rows)}
m['quality']=quality;m['correction']=window(float(t[0]),float(t[-1]))
for i,g in enumerate(m['gaps_min_5s']):
    if not g['recovered']:continue
    e=g['end_s']; next_start=m['gaps_min_5s'][i+1]['start_s'] if i+1<len(m['gaps_min_5s']) else float(t[-1])+1
    stop=min(e+20,next_start)
    ca=accepted[(accepted>=e)&(accepted<next_start)];ct=trusted[(trusted>=e)&(trusted<next_start)]
    av=float(ca[0]) if len(ca) else None;tv=float(ct[0]) if len(ct) else None
    g['recovery_quality']={'rtk_return_2s':window(e,min(e+2,next_start)),
      'rtk_return_20s':window(e,stop),'until_next_gap':window(e,next_start),
      'first_submit_delay_s':None if av is None else av-e,'first_trusted_delay_s':None if tv is None else tv-e,
      'first_submit_2s':None if av is None else window(av,min(av+2,next_start)),
      'submitted_20s':int(np.sum((ca>=e)&(ca<=stop))),
      'quality_reason_20s':count([r for r in rows if e<=float(r['timestamp'])-t0<=stop])}
(p/'run10_metrics.json').write_text(json.dumps(m,indent=2,allow_nan=False))
print(json.dumps({'correction':m['correction'],'quality':quality},indent=2))
