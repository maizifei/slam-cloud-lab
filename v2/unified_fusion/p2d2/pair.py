#!/usr/bin/env python3
"""Join every arm on the same immutable tape and report paired reference diagnostics."""
import csv,json,sys
from pathlib import Path
import numpy as np
root=Path(sys.argv[1]);out=Path(sys.argv[2])
cases={}
for scene in ('campus','circle'):
 rows={};tracks={}
 for arm in ('unweighted','weighted','no_gnss'):
  p=root/f'p2d2-{scene}-{arm}'/'replay'
  r=p/'report.json'
  if not r.is_file():continue
  rows[arm]=json.loads(r.read_text())
  for k,f in [('lio','lio_local.tum'),('local','hf_local.tum'),('global','traj_online.txt')]:
   x=p/'C00'/f
   if x.is_file() and x.stat().st_size:tracks[f'{arm}/{k}']=np.loadtxt(x,ndmin=2)
 c=dict(reports={k:v['passed'] for k,v in rows.items()},all_three=len(rows)==3)
 if len(rows)==3:
  a,b,n=(rows[k]['input']['tape'] for k in ('unweighted','weighted','no_gnss'))
  c['same_full_tape']=a==b
  c['same_lio_imu_tapes']=all(a['topics'][k]==n['topics'][k] for k in ('/livox/imu','/lio/odom'))
  c['no_gnss_physical']=set(n['topics'])=={'/livox/imu','/lio/odom'}
  c['same_lio_trajectory']=all(np.array_equal(tracks['unweighted/lio'],tracks[k+'/lio']) for k in ('weighted','no_gnss'))
  # Evaluate ALL local variants and positive global variants on one common reference-clock intersection.
  ref=root/f'p2d2-tape-{scene}'/'private-reference.csv'
  if ref.is_file():
   with ref.open() as f:r=np.asarray([[float(x[k]) for k in ('timestamp','x','y','z')] for x in csv.DictReader(f)])
   def eval_names(names):
    if not all(n in tracks for n in names):return None
    ok=np.ones(len(r),bool);pos={};t=r[:,0]
    for k in names:
     a=tracks[k];j=np.searchsorted(a[:,0],t).clip(1,len(a)-1);ok&=(t>=a[0,0])&(t<=a[-1,0])&(a[j,0]-a[j-1,0]<=.2)
     pos[k]=np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in (1,2,3)])
    if ok.sum()<100:return dict(samples=int(ok.sum()),metrics=None)
    y=r[ok,1:];m={}
    for k in names:
     x=pos[k][ok];u,_,v=np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)));d=np.eye(3);d[-1,-1]=np.linalg.det(u@v);R=u@d@v;e=(x-x.mean(0))@R+y.mean(0)-y
     m[k]=dict(rmse=float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),xy=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),z=float(np.sqrt(np.mean(e[:,2]**2))))
    return dict(samples=int(ok.sum()),span_s=float(np.ptp(t[ok])),metrics=m)
   names=['unweighted/lio','unweighted/local','weighted/local','no_gnss/local']
   c['full_local_paired']=eval_names(names)
   c['global_paired']=eval_names(names+['unweighted/global','weighted/global']) if scene=='campus' else None
  c['passed']=all(c[k] for k in ('same_full_tape','same_lio_imu_tapes','no_gnss_physical','same_lio_trajectory')) and all(c['reports'].values())
 else:c['passed']=False
 cases[scene]=c
p=dict(stage='P2-D2',cases=cases,passed=all(c['passed'] for c in cases.values()),diagnostic_reference_only=True,formal_admission=False,promotion=False)
out.write_text(json.dumps(p,indent=2,allow_nan=False)+'\n');print(json.dumps(p,indent=2));assert p['passed']
