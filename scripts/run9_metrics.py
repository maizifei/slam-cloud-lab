#!/usr/bin/env python3
"""Causal checkpoint errors and all RTK non-fixed intervals, without using GT/RTK for tuning."""
import hashlib, json, sys
from pathlib import Path
import numpy as np

p, ev, seq = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
sys.path.insert(0, str(ev/'eval'))
from eval import evaluate_trajectory
from readers import read_ground_truth

def load(name, sep=None, skip=0, cols=None):
    a = np.loadtxt(p/name, delimiter=sep, skiprows=skip, ndmin=2, usecols=cols)
    if not len(a) or not np.isfinite(a).all(): raise ValueError(name)
    return a

def rms(a):
    return float(np.sqrt(np.mean(np.square(a)))) if len(a) else None

def errors(rows):
    a = np.array([[r['e'],r['n'],r['z']] for r in rows]).reshape(-1,3)
    return {'n':len(rows),'ids':[r['id'] for r in rows],
            'rmse_3d':rms(np.linalg.norm(a,axis=1)),
            'rmse_xy':rms(np.linalg.norm(a[:,:2],axis=1)),
            'rmse_z':rms(a[:,2]),'mean_z':float(np.mean(a[:,2])) if len(a) else None}

def steps(a, start=None, end=None):
    t = a[1:,0]; dt = np.diff(a[:,0]); d = np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1)
    mask = (dt>0)
    if start is not None: mask &= t>=start
    if end is not None: mask &= t<=end
    v=d[mask]; ids=np.flatnonzero(mask)
    if len(v)==0: return {'n':0,'max_m':None,'p99_m':None}
    i=ids[int(np.argmax(v))]
    return {'n':len(v),'max_m':float(d[i]),'p99_m':float(np.percentile(v,99)),
            't_relative_s':float(t[i]-t0),'dt_at_max_s':float(dt[i])}

rtk=np.loadtxt(ev/'data'/seq/'rtk.txt'); t0=rtk[0,0]
fixed=rtk[:,4]==4
runs=np.where(np.diff(np.r_[False,~fixed,False]))[0].reshape(-1,2)
gaps=[]
for a,b in runs:
    start=rtk[a,0]; end=rtk[b,0] if b<len(rtk) else rtk[-1,0]+float(np.median(np.diff(rtk[:,0])))
    if end-start>=5: gaps.append((start,end,bool(b<len(rtk))))

online=load('traj_online.txt'); lio=load('lio_local.tum'); align=load('reference_alignment.csv',',',1,range(9))
odom=load('hf_odom.tum'); world_odom=load('hf_world_odom.tum')
gt=read_ground_truth(str(ev/'ground_truth'/f'{seq}.csv'))
assoc=evaluate_trajectory(str(p/'traj_online.txt'),[{'point_id':g['id'],'timestamp':g['timestamp']} for g in gt if online[0,0]<=g['timestamp']<=online[-1,0]],{g['id']:g for g in gt},json.loads((p/'enu_origin.json').read_text()))
if not assoc: raise ValueError('no causal checkpoint association')
checkpoints=[]
for a in assoc:
    g=a['gt_point']; t=g['timestamp']
    i=np.searchsorted(rtk[:,0],t); j=min((max(0,i-1),min(i,len(rtk)-1)),key=lambda j:abs(rtk[j,0]-t))
    status='unknown' if abs(rtk[j,0]-t)>.2 else 'fixed' if fixed[j] else 'nonfixed'
    e=np.asarray(a['extracted_point']['position'])-np.asarray(g['position'])
    checkpoints.append({'id':a['gt_idx'],'t':t,'t_relative_s':float(t-t0),'env':g['env'],'rtk_quality':status,'e':float(e[0]),'n':float(e[1]),'z':float(e[2])})
# Gravity direction in the LIO frame, insensitive to yaw; compare to last pre-gap alignment.
q=align[:,5:9]; q=q/np.linalg.norm(q,axis=1,keepdims=True)
x,y,z,w=q.T
direction=np.stack((2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)),axis=1)
gap_results=[]
for start,end,recovered in gaps:
    before=np.flatnonzero(align[:,0]<start); during=(align[:,0]>=start)&(align[:,0]<end)
    tilt=None; rot_z=None; trans_z=None
    if len(before) and during.any():
        k=before[-1]; dd=direction[during]-direction[k]
        angles=np.degrees(np.arccos(np.clip(direction[during]@direction[k],-1,1)))
        tt=align[during,0]; valid=(tt>=lio[0,0])&(tt<=lio[-1,0])
        tilt={'p95_deg':float(np.percentile(angles,95)),'max_deg':float(angles.max()),'n':len(angles)}
        if valid.any():
            lp=np.column_stack([np.interp(tt[valid],lio[:,0],lio[:,j]) for j in (1,2,3)])
            rot_z=rms(np.sum(dd[valid]*lp,axis=1))
            trans_z=rms(align[during,4][valid]-align[k,4])
    g={'start_s':float(start-t0),'end_s':float(end-t0),'duration_s':float(end-start),'recovered':recovered,
       'checkpoints':errors([r for r in checkpoints if start<=r['t']<end]),
       'tilt_change':tilt,'rotation_z_change_rms_m':rot_z,'translation_z_change_rms_m':trans_z}
    if recovered:
        g['recovery_2s']={'world':steps(online,end,end+2),'odom':steps(odom,end,end+2),
                          'world_to_odom':steps(world_odom,end,end+2)}
    gap_results.append(g)
diag=json.loads((p/'diagnostics.json').read_text())
m=json.loads((p/'metrics.json').read_text())
def sha256(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''): h.update(block)
    return h.hexdigest()
expected=None
if len(sys.argv)>4:
    import yaml
    meta=yaml.safe_load((Path(sys.argv[4])/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    expected=next(int(v['message_count']) for v in meta['topics_with_message_count'] if v['topic_metadata']['name']=='/rtk/livox_lidar')
result={'sequence':seq,'expected_lio_scans':expected,'total_checkpoints':len(gt),'all':errors(checkpoints),'aligned_rmse_3d':m.get('rmse_3d_rel'),
        'by_rtk_quality':{s:errors([r for r in checkpoints if r['rtk_quality']==s]) for s in ('fixed','nonfixed','unknown')},
        'by_env':{s:errors([r for r in checkpoints if r['env']==s]) for s in sorted({g['env'] for g in gt})},
        'gaps_min_5s':gap_results,'checkpoints':checkpoints,'lio_sha256':sha256(p/'lio_local.tum'),
        'lio_samples':len(lio),'lio_duration_s':float(lio[-1,0]-lio[0,0]),
        'global_duration_s':float(online[-1,0]-online[0,0]),'global_samples':len(online),
        'world_step':steps(online),'odom_step':steps(odom),'world_to_odom_step':steps(world_odom),
        'factors':diag['factors'],'adapter':json.loads((p/'adapter_summary.json').read_text())}
(p/'run9_metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
print(json.dumps({k:result[k] for k in ('sequence','all','by_rtk_quality','lio_samples','global_duration_s','world_step')},indent=2))
