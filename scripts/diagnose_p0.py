#!/usr/bin/env python3
"""Analyze measured HF reference-frame states, graph insertion, bias and continuity."""
import csv,json,re,sys
from collections import Counter
from pathlib import Path
import numpy as np

p,ev,seq=Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3]
sys.path.insert(0,str(ev/'eval'))
from eval import evaluate_trajectory
from readers import read_ground_truth

def load(name,delimiter=None,skiprows=0):
    a=np.loadtxt(p/name,delimiter=delimiter,skiprows=skiprows,ndmin=2)
    if len(a)==0 or not np.isfinite(a[:,:1]).all(): raise ValueError(name)
    return a
def rms(a): return float(np.sqrt(np.mean(np.asarray(a)**2))) if len(a) else None
def summary(a):
    a=np.asarray(a)
    a=a[np.isfinite(a)]
    return dict(n=int(a.size),rms=rms(a),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max())) if len(a) else dict(n=0)
def norm(a):return np.linalg.norm(a,axis=1)
def rotations(q):
    q=q/np.linalg.norm(q,axis=1,keepdims=True)
    x,y,z,w=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)
def interp(a,t):
    return np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in (1,2,3)])
def phase(t):
    return {'fixed_initial':t<gap_start,'nonfixed':(t>=gap_start)&(t<gap_end),'recovered':t>=gap_end}
def by_phase(t,a):
    return {key:summary(a[m]) for key,m in phase(t).items()}
def step(a):
    d=norm(np.diff(a[:,1:4],axis=0));dt=np.diff(a[:,0]);i=int(np.argmax(d))
    return dict(max_m=float(d[i]),timestamp=float(a[i+1,0]-t0),dt_s=float(dt[i]),max_dt_s=float(dt.max()),p99_m=float(np.percentile(d,99)))
rtk=np.loadtxt(ev/'data'/seq/'rtk.txt');t0=rtk[0,0]
nonfixed=rtk[:,4]!=4
runs=np.where(np.diff(np.r_[False,nonfixed,False]))[0].reshape(-1,2)
a,b=max(runs,key=lambda ab:ab[1]-ab[0]);gap_start=rtk[a,0];gap_end=rtk[b,0] if b<len(rtk) else rtk[-1,0]+.1
online=load('traj_online.txt');lio=load('lio_local.tum');opt=load('hf_optimized.tum');odom=load('hf_odom.tum');world_odom=load('hf_world_odom.tum')
align=load('reference_alignment.csv',',',1);states=load('optimized_state.csv',',',1)
assert len(align)>10 and len(opt)>10 and len(states)>10,'missing optimizer evidence'
assert np.isfinite(align[:,:9]).all() and np.isfinite(opt).all(),'nonfinite pose diagnostic'
gt=read_ground_truth(str(ev/'ground_truth'/f'{seq}.csv'))
assoc=evaluate_trajectory(str(p/'traj_online.txt'),[{'point_id':g['id'],'timestamp':g['timestamp']} for g in gt if online[0,0]<=g['timestamp']<=online[-1,0]],{g['id']:g for g in gt},json.loads((p/'enu_origin.json').read_text()))
if not assoc:raise ValueError('no checkpoint associations')
checkpoint=[]
for a in assoc:
    e=np.asarray(a['extracted_point']['position'])-np.asarray(a['gt_point']['position'])
    checkpoint.append(dict(id=a['gt_idx'],env=a['gt_point']['env'],e=float(e[0]),n=float(e[1]),z=float(e[2]),error_m=float(np.linalg.norm(e))))
groups={g:summary([v['error_m'] for v in checkpoint if v['env']==g]) for g in ('outdoor','indoor','transition')}
# The graph exports the corrected T_W_L, in contrast to its centered keyframe coordinates.
# Match optimized GTSAM pose and alignment by optimization timestamp (not publication timestamp).
i=np.searchsorted(opt[:,0],align[:,0]);valid=(i<len(opt))&(align[:,0]>=lio[0,0])&(align[:,0]<=lio[-1,0])
i=np.minimum(i,len(opt)-1);valid&=np.abs(opt[i,0]-align[:,0])<1e-5
aa=align[valid];o=opt[i[valid]];assert len(o)>10,'no exact optimizer/alignment timestamp associations'
t=aa[:,0];rl=rotations(aa[:,5:9]);lp=interp(lio,t);rp=np.einsum('nij,nj->ni',rl,lp)
pred=rp+aa[:,2:5];res=o[:,1:4]-pred
k0=np.flatnonzero(t<gap_start);assert len(k0),'no pre-outage alignment'
k0=int(k0[-1])
delta_rot=rp-(lp@rl[k0].T);delta_trans=aa[:,2:5]-aa[k0,2:5]
# Gravity direction change relative to the last available pre-outage transform.
tilt=np.degrees(np.arccos(np.clip(np.sum(rl[:,2,:]*rl[k0,2,:],axis=1),-1,1)))
roll=np.degrees(np.arctan2(rl[:,2,1],rl[:,2,2]));pitch=np.degrees(np.arcsin(np.clip(-rl[:,2,0],-1,1)))
yaw=np.degrees(np.unwrap(np.arctan2(rl[:,1,0],rl[:,0,0])))
with (p/'alignment_decomposition.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['t','roll_deg','pitch_deg','yaw_deg','tilt_change_deg','rot_z_change_m','translation_z_change_m','opt_residual_z_m','opt_residual_3d_m'])
    w.writerows(zip(t-t0,roll,pitch,yaw,tilt,delta_rot[:,2],delta_trans[:,2],res[:,2],norm(res)))
# A factor is 'buffered' when HF accepted insertion into its buffers, not proof of optimizer consumption.
pattern=r'HF_DIAG_FACTOR,(LioAbsolute|GNSS_fixed),([0-9.]+),(buffered|association_rejected|buffer_rejected),([^,\r\n]+),([^\r\n]+)'
counts={};factors=[]
for m in re.finditer(pattern,(p/'hf.log').read_text()):
    name,ts,status,kt,dt=m.groups()
    try: ts,kt,dt=map(float,(ts,kt,dt))
    except ValueError:continue
    factors.append((name,ts,status,kt,dt))
for name in ('LioAbsolute','GNSS_fixed'):
    rows=[r for r in factors if r[0]==name];c=Counter(r[2] for r in rows)
    counts[name]={key:int(c[key]) for key in ('buffered','association_rejected','buffer_rejected')}
    counts[name]['abs_association_ms']=summary([abs(r[4])*1000 for r in rows if r[2]=='buffered'])
    counts[name]['buffered_over_25ms']=sum(abs(r[4])>.025 for r in rows if r[2]=='buffered')
assert counts['LioAbsolute']['buffered']>100 and counts['GNSS_fixed']['buffered']>10,'missing factor evidence'
with (p/'factor_events.csv').open('w',newline='') as f:
    w=csv.writer(f);w.writerow(['measurement','measurement_timestamp','status','state_timestamp','signed_dt_s']);w.writerows(factors)
result=dict(
    rtk_gap_s=[float(gap_start-t0),float(gap_end-t0)],
    checkpoints=checkpoint,groups=groups,
    alignment=dict(samples=len(aa),max_gravity_tilt_deg=summary(np.hypot(roll,pitch)),
                   tilt_change_deg=by_phase(t,tilt),yaw_change_deg=by_phase(t,np.abs(yaw-yaw[k0])),
                   translation_change_m=by_phase(t,norm(delta_trans)),
                   abs_rotation_z_change_m=by_phase(t,np.abs(delta_rot[:,2])),
                   abs_translation_z_change_m=by_phase(t,np.abs(delta_trans[:,2])),
                   residual_3d_m=by_phase(t,norm(res)),residual_z_m=by_phase(t,np.abs(res[:,2]))),
    optimized_state=dict(samples=len(opt),report_lag_s=summary(states[:,1]-states[:,0]),
                         accel_bias_norm=by_phase(states[:,0],norm(states[:,2:5])),
                         gyro_bias_norm=by_phase(states[:,0],norm(states[:,5:8]))),
    continuity=dict(world=step(online),odom=step(odom),world_to_odom=step(world_odom)),
    factors=counts,lio_samples=len(lio),global_samples=len(online),
    global_duration_s=float(online[-1,0]-online[0,0]),
    lio_duration_s=float(lio[-1,0]-lio[0,0]))
(p/'diagnostics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
print(json.dumps({k:v for k,v in result.items() if k not in ('checkpoints','alignment','optimized_state')},indent=2))
