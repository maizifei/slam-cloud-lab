"""Auditable reference-frame hypotheses from RTK only; no fitting to HF for primary metric."""
import json, pathlib, datetime as dt, math, collections
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
import yaml
E=pathlib.Path('evidence/run13b2');E.mkdir(parents=True,exist_ok=True)
P=pathlib.Path('previous/run13b')
D=pathlib.Path('msn_eval/01_0705_outdoor_open-sky')
A=json.load(open(P/'input_audit.json'));R=P/'R0';origin=np.array(json.load(open(R/'enu_origin.json')))
cfg=yaml.safe_load((D/'config.yaml').read_text().replace('%YAML:1.0',''))
lever=np.array(cfg['antlever']);assert lever.shape==(3,)
G=np.loadtxt(D/'GroundTruth.TXT');assert G.shape[1]==8 and np.isfinite(G).all() and np.all(np.diff(G[:,0])>0)
rtk=[]
for line in next(D.glob('GNSS/raw/rtk*.txt')).read_text().splitlines():
 if not line.strip() or line.startswith('%'):continue
 f=line.split();t=dt.datetime.strptime(' '.join(f[:2]),'%Y/%m/%d %H:%M:%S.%f').replace(tzinfo=dt.timezone.utc).timestamp()-18
 rtk.append([t,*map(float,f[2:5]),int(f[5]),*map(float,f[7:10])])
rtk=np.array(rtk);assert np.all(np.diff(rtk[:,0])>0)
gps0=315964800;week=math.floor((rtk[0,0]-gps0+18)/604800);G[:,0]+=gps0+week*604800-18
def ecef(lla):
 lat,lon,h=np.array(lla).T;lat=np.deg2rad(lat);lon=np.deg2rad(lon);a=6378137.;e2=6.6943799901413165e-3;n=a/np.sqrt(1-e2*np.sin(lat)**2)
 return np.stack([(n+h)*np.cos(lat)*np.cos(lon),(n+h)*np.cos(lat)*np.sin(lon),(n*(1-e2)+h)*np.sin(lat)],axis=-1)
lat,lon=np.deg2rad(origin[:2]);M=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
xyz=(ecef(rtk[:,1:4])-ecef(origin))@M.T
H=np.loadtxt(R/'traj_online.txt');L=np.loadtxt(R/'lio_local.tum');F=np.loadtxt(R/'hf_local.tum')
assert all(np.isfinite(x).all() and np.all(np.diff(x[:,0])>0) for x in [H,L,F])
def interp(t,arr):
 return np.stack([np.interp(t,arr[:,0],arr[:,j]) for j in range(1,4)],axis=1)
def metric(err):
 return dict(n=len(err),rmse_3d=float(np.sqrt(np.mean(np.sum(err**2,axis=1)))),rmse_xy=float(np.sqrt(np.mean(np.sum(err[:,:2]**2,axis=1)))),rmse_z=float(np.sqrt(np.mean(err[:,2]**2))),mean_z=float(err[:,2].mean()),p95_3d=float(np.quantile(np.linalg.norm(err,axis=1),.95)))
# Reference audit uses the complete recording span, not estimated trajectory outputs.
start=float(L[0,0]);end=start+734.267995377 # approximate bag bounds from Run13-A audit
valid=(rtk[:,4]==1)&(rtk[:,0]>=max(start,G[0,0]))&(rtk[:,0]<=min(end,G[-1,0]))
T=rtk[valid,0];X=xyz[valid];assert len(T)>100
Pgt=interp(T,G);Q=Slerp(G[:,0],Rotation.from_quat(G[:,4:8]))(T).as_matrix()
# Calibrate translation on an initial fixed window only; use remaining samples for frame discrimination.
cal=T<=T[0]+30;test=~cal;assert cal.sum()>=15 and test.sum()>=50
axes={'ENU':np.eye(3),'NED':np.array([[0,1,0],[1,0,0],[0,0,-1]]),'NWU':np.array([[0,-1,0],[1,0,0],[0,0,1]])}
# hypotheses describe reference point and orientation direction; policy keeps ambiguity explicit.
candidates=[]
for name,B in axes.items():
 for point in ('antenna','body'):
  for sense in (('none',) if point=='antenna' else ('body_to_world','world_to_body')):
   rot=Q if sense!='world_to_body' else np.swapaxes(Q,1,2)
   p=(Pgt+(np.einsum('nij,j->ni',rot,lever) if point=='body' else 0))@B.T
   shift=(X[cal]-p[cal]).mean(axis=0)
   err=p+shift-X
   candidates.append(dict(axis=name,point=point,quaternion=sense,shift=shift.tolist(),fit=metric(err[cal]),holdout=metric(err[test])))
candidates.sort(key=lambda r:r['holdout']['rmse_3d'])
# Additional diagnostic: a local tangent frame may have arbitrary yaw. Fit a planar
# rotation plus translation from early RTK only, report on disjoint later samples.
# Do not silently mix these with convention-only candidates.
yaw_diagnostics=[]
yc=T<=T[0]+90;yt=~yc
for name,B in axes.items():
 for point in ('antenna','body'):
  for sense in (('none',) if point=='antenna' else ('body_to_world','world_to_body')):
   rot=Q if sense!='world_to_body' else np.swapaxes(Q,1,2)
   p=(Pgt+(np.einsum('nij,j->ni',rot,lever) if point=='body' else 0))@B.T
   a=p[yc,:2]-p[yc,:2].mean(axis=0);b=X[yc,:2]-X[yc,:2].mean(axis=0)
   if min(np.linalg.norm(np.ptp(a,axis=0)),np.linalg.norm(np.ptp(b,axis=0)))<5:continue
   yaw=float(np.arctan2(np.sum(a[:,0]*b[:,1]-a[:,1]*b[:,0]),np.sum(a*b)))
   Z=Rotation.from_euler('z',yaw).as_matrix()
   pp=p@Z.T;shift=(X[yc]-pp[yc]).mean(axis=0);err=pp+shift-X
   yaw_diagnostics.append(dict(axis=name,point=point,quaternion=sense,yaw_deg=float(np.rad2deg(yaw)),shift=shift.tolist(),fit=metric(err[yc]),holdout=metric(err[yt])))
yaw_diagnostics.sort(key=lambda r:r['holdout']['rmse_3d'])
# Independently score B1 on fixed time overlap; compare HF body with candidate GT body position.
# GT point uncertainty and conditional translation are not hidden as absolute accuracy.
results=[]
for c in candidates:
 B=axes[c['axis']];shift=np.array(c['shift'])
 mask=(G[:,0]>=H[0,0])&(G[:,0]<=H[-1,0]);t=G[mask,0];assert len(t)>100
 gt=G[mask,1:4]@B.T+shift
 if c['point']=='antenna':
  # No justified orientation direction for antenna hypothesis; list both rather than choose from HF.
  senses=['body_to_world','world_to_body']
 else:senses=[c['quaternion']]
 for sense in senses:
  rot=Rotation.from_quat(G[mask,4:8]).as_matrix()
  if sense=='world_to_body':rot=np.swapaxes(rot,1,2)
  target=gt if c['point']=='body' else gt-np.einsum('nij,j->ni',rot,lever)@B.T
  est=interp(t,H)
  err=est-target
  # Relative displacement metric initialized at first evaluation timestamp, translation only.
  relative=err-err[0]
  res=dict(axis=c['axis'],point=c['point'],quaternion=sense,reference_rtk_holdout=c['holdout'],hf_conditioned=metric(err),hf_relative_first=metric(relative),first_utc=float(t[0]),last_utc=float(t[-1]))
  results.append(res)
  # For independent rank #1, preserve detailed errors for diagnosis, never select based on these.
  if c is candidates[0]:
   np.savetxt(E/f'errors_best_rtk_{sense}.csv',np.column_stack([t,est,target,err]),delimiter=',',header='utc,hf_e,hf_n,hf_u,gt_e,gt_n,gt_u,err_e,err_n,err_u',comments='')
out=dict(gnss_origin=origin.tolist(),reference_rows=len(G),reference_interval_s=float(G[-1,0]-G[0,0]),reference_dt_median=float(np.median(np.diff(G[:,0]))),rtk_cal_n=int(cal.sum()),rtk_holdout_n=int(test.sum()),fit_method='translation only from first 30s of fixed RTK; same-input conditional origin, not absolute ground truth',candidate_ranking=candidates,yaw_diagnostics_90s=yaw_diagnostics,conditional_hf_metrics=results,reference_frame_verified=False,limitations=['Reference origin and physical point not independently documented; metrics conditional.','RTK and GNSS/INS reference may have correlated errors.','No estimator parameters changed; no future/full trajectory fit to estimator.'])
(E/'evaluation.json').write_text(json.dumps(out,indent=2))
np.savetxt(E/'groundtruth_utc_raw.tum',G,fmt='%.9f')
np.savetxt(E/'rtk_enu.csv',np.column_stack([rtk[:,0],xyz,rtk[:,4:]]),delimiter=',',header='utc,e,n,u,q,sdn,sde,sdu',comments='')
print(json.dumps({'best_rtk':candidates[:3],'hf_conditioned':results[:3]},indent=2))
