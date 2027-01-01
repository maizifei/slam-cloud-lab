"""Source-only batch trajectory correction. Two predeclared arms:
robust fixed GNSS only, and GNSS + source survey FIT ids. No query data;
source held-out ids are only evaluated after solve. Not a live HF algorithm."""
import sys,csv
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares,root
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import *
from geom_assets import verify_tape,scan_rows,pcd,voxel,write_pcd,sha
sys.path.insert(0,str(H.parent/'map0'))
from coordinate_eval import enu_to_latlon,latlon_to_utm
DATUM=48.22;KNOT_S=20.;GSIG=np.array([.5,.5,.75]);SSIG=np.array([.08,.08,.10]);OSIG=np.array([.20,.20,.15])
def rz(y):
    y=np.asarray(y);return Rotation.from_rotvec(np.column_stack((np.zeros_like(y),np.zeros_like(y),y)))
def project(x,origin):
    x=np.asarray(x).copy();x[:,2]-=DATUM
    return np.array([latlon_to_utm(*enu_to_latlon(a,*origin)) for a in x])
def inverse_survey(y,origin):
    # Invert the exact frozen evaluator projection, not a fit to survey.
    ret=[]
    for p in y:
        v=root(lambda a:np.asarray(latlon_to_utm(a[0],a[1],p[2]))[:2]-p[:2],origin[:2])
        assert v.success and np.linalg.norm(v.fun)<1e-4
        ret.append([v.x[0],v.x[1],p[2]+DATUM])
    return enu(np.asarray(ret),origin)
def bracket(epochs,knots):
    j=np.searchsorted(knots,epochs,side='right');lo=np.clip(j-1,0,len(knots)-2);f=(epochs-knots[lo])/(knots[lo+1]-knots[lo]);assert np.all(f>=-1e-8) and np.all(f<=1+1e-8)
    return lo,f
def solve(mode,tape,intake,official,shadow,out):
    m=verify_tape(tape,'stadtgarten_seq1');r=read(intake/'report.json');sh=read(shadow/'report.json')
    assert mode in ('gnss','survey-fit') and sha(official)==r['survey']['official_hashes']['stadtgarten_seq1'] and sh['source_manifest_sha256']==sha(tape/'source-manifest.json')
    assert sh['source_prefix_gnss']['qualified'] and not sh['global_map_admission']
    T=np.array(sh['source_prefix_gnss']['T_target_map']);R0=Rotation.from_matrix(T[:3,:3]);t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');origin=v[0,:3];c=read(tape/'calibration.json');base=np.array(c['t_imu_base_m']);ant=np.array(c['t_imu_antenna_m'])
    # Fixed receiver status only, associate on source time before decimation.
    f=np.flatnonzero(v[:,3]==4);i,x,Q=interp(t,P,gt[f]);f=f[i];gs=gt[f]
    gp=apply(T,x);ga=(R0*Q).apply(ant);gy=enu(v[f,:3],origin)
    _,sel=np.unique((gs-gs[0])//NS,return_index=True);sel=np.sort(sel);assert len(sel)>300
    # Parse only survey fit rows for optimization. Heldout numeric coordinates
    # are accessed below only after least_squares returns.
    rows=list(csv.DictReader(official.open()));fitids=set(r['survey']['source_fit_ids']);heldids=set(r['survey']['source_heldout_ids']);assert len(fitids)==len(heldids)==18 and not fitids&heldids
    if mode=='survey-fit':
        fr=[a for a in rows if a['point_id'] in fitids];ft=np.array([ns(a['timestamp']) for a in fr],np.int64);i,sp,SQ=interp(t,P,ft);assert len(i)==18
        sp=apply(T,sp);sa=(R0*SQ).apply(base)
        sy=inverse_survey(np.array([[float(a[k]) for k in ('easting','northing','height')] for a in fr]),origin)
    else:
        ft=np.empty(0,np.int64);sp=sa=sy=np.empty((0,3))
    knots=np.arange(t[0],t[-1],int(KNOT_S*NS),dtype=np.int64);knots=np.append(knots,t[-1]);N=len(knots)
    # Interpolate source knot poses with no extrapolation. Real LIO gap >0.1s
    # may affect a knot; use nearest interpolation with explicitly bounded 0.5s.
    ii,kp,kq=interp(t,P,knots,max_ns=500_000_000);assert len(ii)==N;kp=apply(T,kp)
    gl,gf=bracket(gs[sel],knots);sl,sf=bracket(ft,knots)
    def corr(z,lo,a):
        q=(1-a[:,None])*z[lo]+a[:,None]*z[lo+1];return q[:,:3],q[:,3]
    def predict(z,lo,a,p,l):
        d,y=corr(z,lo,a);return p+d+rz(y).apply(l)
    def robust(v):
        # Cauchy block norm with cutoff 2 normalized units, only GNSS term.
        n=np.linalg.norm(v,axis=1);w=np.ones(len(n));k=n>1e-12;w[k]=np.sqrt(np.log1p((n[k]/2)**2)/(n[k]/2)**2)
        return v*w[:,None]
    nsfit=18 if mode=='survey-fit' else 0
    def fun(flat):
        z=flat.reshape(N,4);q=[robust((predict(z,gl,gf,gp[sel],ga[sel])-gy[sel])/GSIG).ravel()]
        if nsfit:q.append(((predict(z,sl,sf,sp,sa)-sy)/SSIG).ravel())
        nominal=np.diff(kp,axis=0);yaw=.5*(z[:-1,3]+z[1:,3]);d=np.diff(z[:,:3],axis=0)
        # Odom relative translation in yaw-corrected frame and yaw random walk.
        q.extend([((d-(rz(yaw).apply(nominal)-nominal))/OSIG).ravel(),np.diff(z[:,3])/np.deg2rad(.7),z[0,:3]/.2,np.array([z[0,3]/np.deg2rad(1.)])])
        return np.concatenate(q)
    nz=3*len(sel)+3*nsfit+3*(N-1)+(N-1)+4
    S=lil_matrix((nz,4*N),dtype=int);q=0
    def blocks(ls,dim):
        nonlocal q
        for j in ls:S[q:q+dim,4*j:4*(j+2)]=1;q+=dim
    blocks(gl,3)
    if nsfit:blocks(sl,3)
    blocks(np.arange(N-1),3);blocks(np.arange(N-1),1);S[q:q+4,:4]=1;q+=4;assert q==nz
    opt=least_squares(fun,np.zeros(4*N),jac_sparsity=S.tocsr(),max_nfev=180,ftol=1e-7,xtol=1e-7,gtol=1e-7,tr_solver='lsmr')
    z=opt.x.reshape(N,4);assert np.isfinite(z).all()
    out.mkdir(parents=True,exist_ok=True)
    # Freeze model and objective before reading heldout control coordinates.
    write(out/'model.json',dict(mode=mode,knots_ns=knots.tolist(),correction_xyz_yaw=z.tolist(),source_prefix_T_enu_map=T.tolist(),origin_lat_lon_h=origin.tolist(),knot_s=KNOT_S,GNSS_sigma_m=GSIG.tolist(),survey_fit_sigma_m=SSIG.tolist(),odom_sigma_m=OSIG.tolist(),yaw_walk_deg=.7,datum_m=DATUM,source_survey_fit_ids=sorted(fitids) if nsfit else [],query_data_used=False,optimizer_success=bool(opt.success),optimizer_status=int(opt.status),optimizer_nfev=int(opt.nfev),cost=float(opt.cost)))
    def corrected(tt):
        i,x,Q=interp(t,P,tt);lo,a=bracket(np.array(tt)[i],knots);d,y=corr(z,lo,a)
        return i,apply(T,x)+d,rz(y)*R0*Q
    # Survey evaluation uses exact UTM convention; no additional fitted transform.
    ts=np.array([ns(a['timestamp']) for a in rows],np.int64);i,sx,SQ=corrected(ts);assert len(i)==36
    pred=project(sx+SQ.apply(base),origin);y=np.array([[float(a[k]) for k in ('easting','northing','height')] for a in rows]);d=pred-y
    fitix=np.array([j for j,k in enumerate(rows) if k['point_id'] in fitids]);heldix=np.array([j for j,k in enumerate(rows) if k['point_id'] in heldids]);fm=metric(d[fitix]);hm=metric(d[heldix])
    i,gx,GQ=corrected(gs);assert len(i)==len(gs);gm=metric(gx+GQ.apply(ant)-gy);pre=metric(gp+ga-gy)
    arr=scan_rows(tape);tscan=np.array([a[1] for a in arr],np.int64);ii,x,Q=corrected(tscan);xs=[];ws=[];raw=0
    for k,j in enumerate(ii):
        a=Q[k].apply(pcd(arr[j][0]))+x[k];raw+=len(a);b,w=voxel(a,np.ones(len(a)),.25);xs.append(b);ws.append(w)
    xyz,w=voxel(np.concatenate(xs),np.concatenate(ws),.25);assert int(w.sum())==raw and len(xyz)>10000
    mp=out/'map.pcd';write_pcd(mp,xyz)
    # Physical deformation diagnostic: relative correction knot increments,
    # not an independent geometric validation or formal map admission.
    outp=dict(stage='Map-4V-source-batch-map',mode=mode,source_manifest_sha256=sha(tape/'source-manifest.json'),source_control_sha256=sha(official),model_sha256=sha(out/'model.json'),map_sha256=sha(mp),map_frame='source_common_ENU',origin_lat_lon_h=origin.tolist(),map_points=len(xyz),source_packet_count=len(ii),raw_points=raw,gnss_sampled_count=len(sel),source_fixed_associated_count=len(gs),optimizer_success=bool(opt.success),optimizer_nfev=int(opt.nfev),optimizer_status=int(opt.status),GNSS_in_sample=gm,prefix_anchor_full_GNSS_residual=pre,survey_direct_fit=fm,survey_direct_heldout=hm,survey_gate_only=bool(opt.success and fm['xyz_rmse_m']<=.25 and hm['xyz_rmse_m']<=.30),survey_fit_used_for_optimizer=bool(nsfit),heldout_never_fit=True,survey_rows=[dict(point_id=a['point_id'],epoch_ns=int(ts[j]),is_fit=a['point_id'] in fitids,error_m=d[j].tolist()) for j,a in enumerate(rows)],max_knot_translation_step_m=float(np.max(np.linalg.norm(np.diff(z[:,:3],axis=0),axis=1))),max_knot_yaw_step_deg=float(np.max(abs(np.rad2deg(np.diff(z[:,3]))))),query_data_used=False,no_loop_closure=True,GNSS_covariance_qualified=False,independent_map_admission=False,promotion=False,formal_accuracy=False)
    write(out/'report.json',outp);print(mode,'optimizer',opt.success,opt.nfev,'survey',fm['xyz_rmse_m'],hm['xyz_rmse_m'],'gnss',gm['xyz_rmse_m'],flush=True)
if __name__=='__main__':solve(sys.argv[1],*map(Path,sys.argv[2:]))
