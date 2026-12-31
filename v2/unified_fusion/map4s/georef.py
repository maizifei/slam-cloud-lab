"""Source-only map-to-ENU and independent survey georeference diagnostic."""
import csv,json,math,sys,decimal
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from contracts import read,write
from geom_assets import sha,verify_tape
NS=10**9
def ns(s):return int(decimal.Decimal(str(s))*NS)
def load_track(p):
    rows=[x.split() for x in p.read_text().splitlines()]
    return np.array([int(x[0]) for x in rows],np.int64),np.array([[float(v) for v in x[1:]] for x in rows])
def interp(t,P,tt,max_ns=100_000_000):
    tt=np.asarray(tt,np.int64);j=np.searchsorted(t,tt)
    # exact endpoint eligible, otherwise no extrapolation.
    inds=np.clip(j,0,len(t)-1);exact=t[inds]==tt;lo=np.clip(j-1,0,len(t)-1);lo=np.where(exact,inds,lo)
    ok=(exact|((j>0)&(j<len(t))))&(tt-t[lo]<=max_ns)&(t[inds]-tt<=max_ns)
    k=np.flatnonzero(ok);u=tt[k];q=inds[k];l=lo[k];f=(u-t[l])/np.maximum(t[q]-t[l],1)
    x=(1-f[:,None])*P[l,:3]+f[:,None]*P[q,:3]
    rot=Slerp((t-t[0])*1e-9,Rotation.from_quat(P[:,3:]))((u-t[0])*1e-9)
    return k,x,rot
def sidecar(p):
    r=[l.split() for l in p.read_text().splitlines() if l.strip() and not l.lstrip().startswith('#')]
    t=np.array([ns(x[0]) for x in r],np.int64);v=np.array([list(map(float,x[1:])) for x in r]);assert v.shape==(len(t),5) and np.isfinite(v).all() and np.all(np.diff(t)>0)
    assert np.all(v[:,3]==v[:,3].astype(int));return t,v
def ecef(a):
    lat,lon=np.deg2rad(a[:,:2]).T;h=a[:,2];e2=6.6943799901413165e-3;N=6378137/np.sqrt(1-e2*np.sin(lat)**2)
    return np.column_stack(((N+h)*np.cos(lat)*np.cos(lon),(N+h)*np.cos(lat)*np.sin(lon),(N*(1-e2)+h)*np.sin(lat)))
def enu(a,origin):
    lat,lon=np.deg2rad(origin[:2]);E=np.array([[-np.sin(lon),np.cos(lon),0],[-np.sin(lat)*np.cos(lon),-np.sin(lat)*np.sin(lon),np.cos(lat)],[np.cos(lat)*np.cos(lon),np.cos(lat)*np.sin(lon),np.sin(lat)]])
    return (ecef(a)-ecef(np.array([origin]))[0])@E.T
def fit(a,b):
    ac=a.mean(0);bc=b.mean(0);U,S,V=np.linalg.svd((a-ac)[:,:2].T@(b-bc)[:,:2]);R=np.eye(3);R[:2,:2]=V.T@np.diag([1,np.linalg.det(V.T@U.T)])@U.T
    T=np.eye(4);T[:3,:3]=R;T[:3,3]=bc-R@ac
    return T,float(S[-1])
def apply(T,x):return x@T[:3,:3].T+T[:3,3]
def metric(d):
    return dict(n=len(d),xyz_rmse_m=float(np.sqrt(np.mean(np.sum(d*d,axis=1)))),horizontal_rmse_m=float(np.sqrt(np.mean(np.sum(d[:,:2]**2,axis=1)))),vertical_rmse_m=float(np.sqrt(np.mean(d[:,2]**2))),max_m=float(np.linalg.norm(d,axis=1).max()))
def fit_metric(x,y,train,held,fitlimit=.25,testlimit=.30):
    if len(train)<8 or len(held)<8:return dict(qualified=False,reason='insufficient_association',train_count=len(train),held_count=len(held))
    T,rank=fit(x[train],y[train]);a=metric(apply(T,x[train])-y[train]);b=metric(apply(T,x[held])-y[held]);passed=rank>1 and a['xyz_rmse_m']<=fitlimit and b['xyz_rmse_m']<=testlimit
    return dict(qualified=passed,T_target_map=T.tolist(),horizontal_cross_cov_min_singular=rank,train=a,heldout=b,fit_limit_m=fitlimit,heldout_limit_m=testlimit)
def run(tape,metadata,official,out):
    m=verify_tape(tape,'stadtgarten_seq1');a=read(metadata/'report.json');assert a['survey']['source_partition_geometry_screen']
    t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');c=read(tape/'calibration.json')
    # Same 0.25/0.30m thresholds as Construction. Predeclared chronological 60/40 split, regardless of results.
    f=np.flatnonzero(v[:,3]==4);j,x,Q=interp(t,P,gt[f]);f=f[j];x+=Q.apply(c['t_imu_antenna_m']);origin=v[0,:3]
    q=enu(v[f,:3],origin);n=int(.6*len(f));r=fit_metric(x,q,np.arange(n),np.arange(n,len(q)))
    r.update(origin_lat_lon_ellipsoid_h=origin.tolist(),fixed_input_count=int((v[:,3]==4).sum()),paired_fixed_count=len(f),source_temporal_policy='first 60 percent accepted fixed epochs fit, last 40 percent held out',no_query_gnss=True)
    if len(f):r.update(first_fixed_ns=int(gt[f[0]]),last_fixed_ns=int(gt[f[-1]]))
    # Independent source survey fit/heldout by exact R partition; not a common-ID cross-session join.
    assert sha(official)==a['survey']['official_hashes']['stadtgarten_seq1']
    rows=list(csv.DictReader(official.open()));ii,x,Q=interp(t,P,[ns(z['timestamp']) for z in rows]);x+=Q.apply(c['t_imu_base_m'])
    ids=[rows[k]['point_id'] for k in ii];y=np.array([[float(rows[k][v]) for v in ('easting','northing','height')] for k in ii])
    train=np.array([i for i,k in enumerate(ids) if k in a['survey']['source_fit_ids']],dtype=int);held=np.array([i for i,k in enumerate(ids) if k in a['survey']['source_heldout_ids']],dtype=int)
    assert set(train).isdisjoint(held) and len(train)+len(held)==len(ids)
    s=fit_metric(x,y,train,held);s.update(associated=len(ids),fit_ids=[ids[i] for i in train],heldout_ids=[ids[i] for i in held],source_survey_only=True)
    write(out/'report.json',dict(stage='Map-4S-Stadtgarten-source-georef',source_manifest_sha256=sha(tape/'source-manifest.json'),source_seq='stadtgarten_seq1',GNSS_ENU=r,survey_UTM=s,query_reference_read=False,query_pose_fit=False,georef_candidate_qualified=r['qualified'] and s['qualified'],formal_accuracy=False,promotion=False))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
