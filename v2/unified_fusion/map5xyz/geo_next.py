"""Retrospective georeference consistency diagnoses only; no factor admission."""
import sys,sqlite3,struct,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt as R
def lock(name,root,file=H/'INPUT_LOCK.json'):
    q=R.read(file)[name];R.meta(q);R.tree(q,root)
def fix(b):
    assert b[:4]==b'\0\1\0\0';s,n=struct.unpack_from('<iI',b,4);l=struct.unpack_from('<I',b,12)[0];i=16+l
    status=struct.unpack_from('<b',b,i)[0];i=4+((i+1-4+1)//2*2)+2;i=4+((i-4+7)//8*8)
    v=struct.unpack_from('<12d',b,i)
    return s*10**9+n,status,np.array(v[:3]),np.array(v[3:]).reshape(3,3)
def ecef(lla):
    la,lo=np.deg2rad(lla[:2]);h=lla[2];a=6378137.;e2=6.6943799901413165e-3;N=a/np.sqrt(1-e2*np.sin(la)**2)
    return np.array([(N+h)*np.cos(la)*np.cos(lo),(N+h)*np.cos(la)*np.sin(lo),(N*(1-e2)+h)*np.sin(la)])
def enu(lla,origin):
    la,lo=np.deg2rad(origin[:2]);A=np.array([[-np.sin(lo),np.cos(lo),0],[-np.sin(la)*np.cos(lo),-np.sin(la)*np.sin(lo),np.cos(la)],[np.cos(la)*np.cos(lo),np.cos(la)*np.sin(lo),np.sin(la)]])
    return A@(ecef(lla)-ecef(origin))
def metric(e):
    e=np.array(e);n=np.linalg.norm(e,axis=1);return dict(n=len(e),rms_m=float(np.sqrt(np.mean(n*n))),horizontal_rms_m=float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),p95_m=float(np.percentile(n,95)),bias_m=e.mean(0).tolist())
def fpv(scene,usr,c1,out):
    out.mkdir(parents=True,exist_ok=True);lock('map5U-FPV2-'+scene+'-GNSS-map-contract',usr)
    q=R.read(U/'map5h/LIO_LOCK.json');R.meta(q);R.tree(q,c1)
    report=R.read(usr/'report.json');rows=[r for r in R.read(usr/'rows.json') if 'T_map_imu' in r and r['cohort'] in ('train','heldout')]
    t=np.array([r['association']['state_ns'] for r in rows],np.int64);train=np.array([r['cohort']=='train' for r in rows]);Ts=np.array([r['T_map_imu'] for r in rows]);x=Ts[:,:3,3];rot=Ts[:,:3,:3];origin=np.array(report['GNSS_origin_lla'])
    assert [r['index'] for r in rows if r['cohort']=='train']==report['train_indices']
    db=c1/'f2a2-bag/f2a2-bag_0.db3'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as sql:
        gn=[fix(b) for (b,) in sql.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/rtk/fixed' ORDER BY m.timestamp,m.id")]
    assert len(gn)==209
    gt=np.array([v[0] for v in gn],np.int64);gp=np.array([enu(v[2],origin) for v in gn]);cov=np.array([np.diag(v[3]) for v in gn])
    # Offset grid is fixed before scoring; same train/holdout rows all models.
    # Fit xyz translation + yaw only. Lever norm <= .5m by spherical projection.
    def target(dt):
        y=[];w=[]
        for stamp in t+int(round(dt*1e9)):
            j=int(np.searchsorted(gt,stamp));assert 0<j<len(gt)
            assert max(stamp-gt[j-1],gt[j]-stamp)<=650_000_000 and gn[j-1][1]>=0 and gn[j][1]>=0
            f=(stamp-gt[j-1])/float(gt[j]-gt[j-1]);y.append((1-f)*gp[j-1]+f*gp[j]);w.append((1-f)*cov[j-1]+f*cov[j])
        return np.array(y),np.array(w)
    baseline,cv=target(0);assert np.max(abs(baseline-np.array([r['position_gnss_enu'] for r in rows])))<1e-7
    T0=np.array(report['yaw_only']['T_enu_map']);xc=x[train].mean(0)
    yaw0=math.atan2(T0[1,0],T0[0,0]);par0=np.r_[yaw0,T0[:3,:3]@xc+T0[:3,3],0.,0.,0.]
    def predict(par,lever):
        a=par[4:7] if lever else np.zeros(3);a=a/max(1.,np.linalg.norm(a)/.5)
        return (x-xc+np.einsum('nij,j->ni',rot,a))@Rotation.from_euler('z',par[0]).as_matrix().T+par[1:4],a
    variants=[];residuals=[]
    for dt in (-.2,-.1,0.,.1,.2):
        try:y,v=target(dt)
        except AssertionError:
            variants.append(dict(offset_s=dt,eligible=False,reason='common cohort clock support unavailable'));continue
        for lever in (False,True):
            def err(par):
                pred,a=predict(par,lever);z=(pred[train]-y[train])/np.sqrt(np.maximum(v[train],.01))
                return np.r_[z.ravel(),a/.25] if lever else z.ravel()
            fit=least_squares(err,par0,loss='soft_l1',f_scale=2.,max_nfev=300)
            pred,a=predict(fit.x,lever);e=pred-y
            result=dict(offset_s=dt,lever_enabled=lever,lever_imu_m=a.tolist(),eligible=True,train=metric(e[train]),heldout=metric(e[~train]),train_objective=float(fit.cost),yaw_rad=float(fit.x[0]),fit_success=bool(fit.success))
            variants.append(result);residuals.append(dict(offset_s=dt,lever_enabled=lever,rows=[dict(index=r['index'],cohort=r['cohort'],error_m=z.tolist()) for r,z in zip(rows,e)]))
    eligible=[v for v in variants if v.get('eligible') and v['fit_success']];assert eligible
    # Descriptive training-only selection. Never select by heldout.
    selected=min(eligible,key=lambda v:v['train_objective']);test=selected['heldout']
    r=dict(stage='completed',scene=scene,original=report['yaw_only'],variants=variants,selected_by_train_objective_only=selected,old_thresholds_met=bool(report['train_span_m']>=10 and test['horizontal_rms_m']<=.5 and test['p95_m']<=1.),hypothesis_not_calibration=True,formal_admission=False,promotion=False,reference_trajectory_used=False)
    R.write(out/'report.json',r);R.write(out/'residuals.json',residuals);print(r,flush=True)
def mag(scene,native,match,out):
    from pyproj import Transformer
    out.mkdir(parents=True,exist_ok=True)
    lock('map5IR3-MAG4D-'+scene+'-native-tape',native,U/'map5p/INPUT_LOCK.json')
    lock('map5P-MAG4D-'+scene+'-motion-match',match,U/'map5st/INPUT_LOCK.json')
    origin=[450700.,3951500.,100.]
    db=native/'native/measurements.sqlite3'
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        gn=[fix(b) for (b,) in c.execute("SELECT cdr FROM measurements WHERE topic='/ublox_gps_node/fix' ORDER BY record_ns,id")]
    gt=np.array([v[0] for v in gn],np.int64);assert np.all(np.diff(gt)>0)
    rows=R.read(match/'rows.json');rep=R.read(match/'report.json');assert rep['stage']=='completed'
    valid=lambda x:x[1]>=0 and np.isfinite(x[2]).all() and abs(x[2][0])>1 and np.isfinite(x[3]).all() and np.diag(x[3]).min()>0
    trans={z:Transformer.from_crs(4326,32600+z,always_xy=True) for z in (51,52,53)}
    outrows=[]
    for r in rows:
        if not r.get('feedback',{}).get('accepted'):continue
        t=r['association']['state_ns'];j=int(np.searchsorted(gt,t))
        if not 0<j<len(gt) or max(t-gt[j-1],gt[j]-t)>1_200_000_000 or not all(valid(gn[k]) for k in (j-1,j)):continue
        f=(t-gt[j-1])/float(gt[j]-gt[j-1]);pos=np.array(r['feedback']['T_output_map_imu'])[:3,3]+origin
        sigma=float(np.sqrt(max((1-f)*gn[j-1][3][0,0]+f*gn[j][3][0,0],(1-f)*gn[j-1][3][1,1]+f*gn[j][3][1,1])))
        er={}
        for z,tf in trans.items():
            u,v=[np.array(tf.transform(g[2][1],g[2][0])) for g in gn[j-1:j+1]];er[str(z)]=((1-f)*u+f*v-pos[:2]).tolist()
        outrows.append(dict(index=r['index'],epoch_ns=t,sigma_m=sigma,projection_residual_m=er))
    assert outrows
    metrics={}
    for z in trans:
        e=np.array([q['projection_residual_m'][str(z)] for q in outrows]);norm=np.linalg.norm(e,axis=1);sigma=np.array([q['sigma_m'] for q in outrows])
        metrics[str(z)]=dict(**metric(e),within_3_reported_sigma_fraction=float(np.mean(norm<=3*sigma)),normalized_radial_median=float(np.median(norm/sigma)))
    r=dict(stage='completed',scene=scene,source_map_sha256=rep['source_map_sha256'],source_native_origin_m=origin,origin_policy='locked previous Map-5-F-R1 coordinate contract; no fitted translation',projection_hypothesis='WGS84 UTM 52N; adjacent zone negative controls',metrics=metrics,n=len(outrows),valid_covariance_only=True,vertical_datum_unverified=True,lever_arm_unverified_zero_hypothesis=True,map_match_reference_assisted_upstream=True,physical_CRS_not_certified=True,formal_admission=False,promotion=False)
    R.write(out/'rows.json',outrows);R.write(out/'report.json',r);print(r,flush=True)
if __name__=='__main__':
    mode,scene,*z=sys.argv[1:];globals()[mode](scene,*map(Path,z))
