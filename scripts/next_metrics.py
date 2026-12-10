#!/usr/bin/env python3
"""Independent initial-only yaw/translation aligned LIO proxy, gravity and anchor evidence."""
import sys,json,csv,hashlib,re
from pathlib import Path
import numpy as np
p,ev,seq=map(Path,sys.argv[1:4])
seq=str(seq)
sys.path.insert(0,str(ev/'eval'))
from coords import convert_extracted_points_to_utm
from readers import read_ground_truth
def rotations(q):
    q=q/np.linalg.norm(q,axis=1,keepdims=True);x,y,z,w=q.T
    return np.stack([1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],axis=1).reshape(-1,3,3)
def ecef(lla):
    la,lo=np.radians(lla[:,0]),np.radians(lla[:,1]);h=lla[:,2]
    a=6378137.;e2=6.6943799901413165e-3;N=a/np.sqrt(1-e2*np.sin(la)**2)
    return np.column_stack([(N+h)*np.cos(la)*np.cos(lo),(N+h)*np.cos(la)*np.sin(lo),(N*(1-e2)+h)*np.sin(la)])
def enu(lla,o):
    la,lo=np.radians(o[:2]);r=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return (ecef(lla)-ecef(np.array([o]))[0])@r.T
def rms(a):return float(np.sqrt(np.mean(np.asarray(a)**2)))
def interp(ts,a,t):return np.column_stack([np.interp(t,ts,a[:,i]) for i in range(a.shape[1])])
lio=np.loadtxt(p/'lio_local.tum',ndmin=2);R=rotations(lio[:,4:8])
origin=json.loads((p/'enu_origin.json').read_text())
# Use the same fixed initial 24 s interval for EVERY run; no GT enters alignment or estimator.
rtk=np.loadtxt(ev/'data'/seq/'rtk.txt');t0=rtk[0,0]
fix=rtk[(rtk[:,4]==4)&(rtk[:,0]>=lio[0,0])&(rtk[:,0]<=min(lio[-1,0],t0+24.0))]
assert len(fix)>10,'insufficient initial alignment samples'
ant=lio[:,1:4]+R@np.array([.023,-.023,.09]);base=lio[:,1:4]+R@np.array([-.073,-.023,-.172])
a=interp(lio[:,0],ant,fix[:,0]);b=enu(fix[:,1:4],origin);ac=a-a.mean(0);bc=b-b.mean(0)
yaw=np.arctan2(np.sum(ac[:,0]*bc[:,1]-ac[:,1]*bc[:,0]),np.sum(ac[:,0]*bc[:,0]+ac[:,1]*bc[:,1]))
c,s=np.cos(yaw),np.sin(yaw);r=np.array([[c,-s,0],[s,c,0],[0,0,1]])
t=b.mean(0)-r@a.mean(0)
gt=read_ground_truth(str(ev/'ground_truth'/f'{seq}.csv'));gt=[g for g in gt if lio[0,0]<=g['timestamp']<=lio[-1,0]]
gtpos=np.array([g['position'] for g in gt])
pos=interp(lio[:,0],base@r.T+t,[g['timestamp'] for g in gt])
utm=np.array([q['position'] for q in convert_extracted_points_to_utm([{'position':x} for x in pos],origin)])
e=utm-gtpos
u,_,v=np.linalg.svd((utm-utm.mean(0)).T@(gtpos-gtpos.mean(0)));D=np.eye(3);D[-1,-1]=np.linalg.det(v.T@u.T);rot=v.T@D@u.T
se3=rms(np.linalg.norm((utm-utm.mean(0))@rot.T+gtpos.mean(0)-gtpos,axis=1))
g=np.loadtxt(p/'lio_filter_state.csv',delimiter=',',skiprows=1,ndmin=2)
assert g.shape[1]==14 and len(g)>=.98*len(lio) and np.isfinite(g).all(),'invalid/missing gravity diagnostic'
unit=g[:,1:4]/np.linalg.norm(g[:,1:4],axis=1,keepdims=True)
tilt=np.degrees(np.arctan2(np.linalg.norm(np.cross(unit,unit[0]),axis=1),unit@unit[0]))
if g[0,-1]==1:assert np.max(tilt)<1e-5 and np.max(np.abs(g[:,10:13]))==0,'fixed gravity moved'
diag=json.loads((p/'diagnostics.json').read_text())
cp=diag['checkpoints']
anchor=list(csv.DictReader((p/'anchor_events.csv').open()))
prior_times=[float(t) for t in re.findall(r'HF_TILT_PRIOR,([0-9.]+),',(p/'hf.log').read_text())]
buffered={round(float(a['measurement_timestamp']),6) for a in csv.DictReader((p/'factor_events.csv').open()) if a['measurement']=='LioAbsolute' and a['status']=='buffered'}
actual=sum(round(t,6) in buffered for t in prior_times)
result={'lio_proxy':{'absolute':rms(np.linalg.norm(e,axis=1)),'z':rms(e[:,2]),'aligned':se3,'matched':len(gt),'initial_fit_rms':rms(np.linalg.norm(a@r.T+t-b,axis=1))},
        'gravity':{'samples':len(g),'fixed':bool(g[0,-1]),'tilt_p95_deg':float(np.percentile(tilt,95)),'tilt_max_deg':float(tilt.max()),'bias_acc_range':np.ptp(g[:,4:7],axis=0).tolist(),'bias_gyro_range':np.ptp(g[:,7:10],axis=0).tolist()},
        'hf_z_rmse':rms([x['z'] for x in cp]),'anchor_events':anchor,'actual_prior_requests_in_graph':actual,
        'lio_sha256':hashlib.sha256((p/'lio_local.tum').read_bytes()).hexdigest()}
(p/'next_metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
print(json.dumps(result,indent=2))
