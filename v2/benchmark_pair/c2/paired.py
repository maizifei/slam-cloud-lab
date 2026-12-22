"""Post-shutdown, evaluator-only same-timestamp LIO/HF comparisons.
Native runners and historical evaluator remain unchanged. Raw reference stays in private CAS.
"""
import argparse, csv, hashlib, json, os, pathlib, sys
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
import yaml
HERE=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from evaluate import pair,stats,rpe,parse_ns,require
REQ=json.loads((HERE/'request.json').read_text())
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(p,q):p.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def traj(p):
    a=np.loadtxt(p,ndmin=2)
    require(a.shape[1]==8 and len(a)>20 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0) and np.max(abs(np.linalg.norm(a[:,4:8],axis=1)-1))<0.01,'valid TUM '+str(p))
    return a
def interpolate(a,t,limit):
    # Explicit support, no extrapolation and no interpolation across excessive gaps.
    t=np.asarray(t);i=np.searchsorted(a[:,0],t);i=np.clip(i,1,len(a)-1)
    before=a[i-1,0];after=a[i,0]
    exact=(t==before)|(t==after)
    valid=(t>=a[0,0])&(t<=a[-1,0])&(exact|(np.maximum(t-before,after-t)<=limit))
    return valid
def points(a,t):
    t=np.asarray(t);return np.column_stack([np.interp(t,a[:,0],a[:,k]) for k in (1,2,3)])
def antenna(a,t,lever):
    # Same epoch used for translation and orientation, lever in IMU frame.
    t=np.asarray(t);return points(a,t)+Slerp(a[:,0]-a[0,0],Rotation.from_quat(a[:,4:8]))(t-a[0,0]).apply(lever)
def fit_yaw(x,y,rotate=True):
    require(len(x)>=20 and len(x)==len(y),'startup support')
    a=x-x.mean(0);b=y-y.mean(0);R=np.eye(3)
    if rotate:
        require(np.linalg.norm(np.ptp(a[:,:2],axis=0))>=1 and np.linalg.norm(np.ptp(b[:,:2],axis=0))>=1,'startup yaw observability')
        U,S,V=np.linalg.svd(a[:,:2].T@b[:,:2]);D=np.eye(2);D[-1,-1]=np.linalg.det(U@V);R[:2,:2]=U@D@V
    tr=y.mean(0)-x.mean(0)@R
    return R,tr,dict(samples=len(x),yaw_deg=float(np.degrees(np.arctan2(R[0,1],R[0,0]))),translation_m=tr.tolist(),fit=stats(x@R+tr-y))
def gauge(c,l,local):
    # E_W maps HF world, not raw LIO. Fit LIO->HF world before lock, when GNSS factors are not admitted.
    a=np.loadtxt(c/'heading_alignment.txt',skiprows=1);lock=float((c/'heading_alignment.txt').read_text().splitlines()[0].split()[0])
    require(a.shape==(4,4) and np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=1e-8),'native heading transform')
    t=l[(l[:,0]>=max(local[0,0],lock-60))&(l[:,0]<lock),0];t=t[interpolate(local,t,REQ['max_pose_bracket_s'])]
    R,tr,fit=fit_yaw(points(l,t),points(local,t))
    fit.update(start=float(t[0]),end=float(t[-1]),native_lock_source_time=lock,reference_used=False,scope='pre-GNSS-lock raw LIO to native HF-local gauge; compose recorded causal ENU heading transform')
    return a,R,tr,fit,lock
def transform_lio(l,t,lever,a,R,tr):
    return (antenna(l,t,lever)@R+tr)@a[:3,:3].T+a[:3,3]
def group(t,l,h,g,mask):
    if int(mask.sum())==0:return None
    return pair(l[mask],h[mask],g[mask])
def export_errors(out,t,l,h,g,extra=None):
    # Avoid persisting raw coordinates/reference under academic dataset storage policy.
    names=['unix_s','lio_err_x','lio_err_y','lio_err_z','hf_err_x','hf_err_y','hf_err_z']
    z=np.column_stack((t,l-g,h-g))
    if extra is not None:
        names+=['quality_class'];z=np.column_stack((z,extra))
    np.savetxt(out/'paired-errors.csv',z,delimiter=',',header=','.join(names),comments='',fmt='%.9f')
def coverage(t,l,h,limit):
    m=interpolate(l,t,limit)&interpolate(h,t,limit)
    return m,dict(reference_epochs=len(t),common_epochs=int(m.sum()),common_fraction=float(m.mean()),lio_supported=int(interpolate(l,t,limit).sum()),hf_supported=int(interpolate(h,t,limit).sum()))
def quality(out,c,t,l,h,g):
    p=c/'gnss_quality.csv'
    if not p.is_file():return {}
    r=list(csv.DictReader(p.open())); q=np.array([float(x['timestamp']) for x in r])
    if not len(q):return {}
    # Last source epoch at/before comparison timestamp; never peek ahead.
    k=np.searchsorted(q,t,side='right')-1
    names=[]
    for i,u in zip(k,t):
        if i<0 or u-q[i]>2.0:names.append('no_recent_gnss_quality_event')
        else:names.append(r[i]['state'])
    return {x:group(t,l,h,g,np.array(names)==x) for x in sorted(set(names))}
def continuity(a):
    dt=np.diff(a[:,0]);dx=np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1)
    require(np.all(dt>0),'trajectory continuity timestamps')
    return dict(duration_s=float(a[-1,0]-a[0,0]),samples=len(a),max_gap_s=float(dt.max()),p95_gap_s=float(np.percentile(dt,95)),max_step_m=float(dx.max()),p95_step_m=float(np.percentile(dx,95)),max_step_speed_mps=float(np.max(dx/dt)),note='sample-rate-dependent raw jump and coverage diagnostics; not motion-compensated recovery qualification')
def native_b1(root,dataset,out):
    n=root/'evidence/native';c=n/'C00';rec=read(n/'execution-receipt.json')
    require(rec['dataset']==dataset and rec['association_pass'] and rec['evaluation_pass'] and rec['replay_pass'] and rec['exact_callbacks'],'native B1 gate')
    b=root/'runner-store'/rec['contract_key'];m=read(b/'bundle-manifest.json')
    ref=b/'reference';ev=read(n/'evaluation.json')
    a=read(b/'conversion.json');params=yaml.safe_load((c/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
    base=np.asarray(params['base']);ant=np.asarray(params['antenna'])
    l=traj(c/'lio_local.tum');h=traj(c/'traj_online.txt');local=traj(c/'hf_local.tum')
    T,R,tr,fit,lock=gauge(c,l,local);cfg=REQ['cases'][dataset]
    audit=read(n/'association_audit.json');summary=read(c/'adapter_summary.json')
    require(set(audit['counts'])=={'GNSS_fixed','LioAbsolute'} and audit['counts']['GNSS_fixed']['buffered']>0 and audit['counts']['LioAbsolute']['buffered']>0,'actual GNSS/LIO factors only')
    q=dict(native_receipt=rec,alignment=fit,reference_type=cfg['reference_type'],reference_independent=dataset=='rtk-slam',source_contract_key=rec['contract_key'],source_manifest_sha256=sha(b/'bundle-manifest.json'),lio_sha256=sha(c/'lio_local.tum'),hf_sha256=sha(c/'traj_online.txt'),calibration_sha256=sha(b/'calibration.json'),adapter_params_sha256=sha(c/'adapter_params.yaml'),native_factors=audit['counts'],gnss_submissions=summary['gnss_submitted'],map_enabled=False,exact_callbacks=True,lio_samples=len(l),hf_samples=len(h),runtime_rate=1,continuity={'lio':continuity(l),'hf':continuity(h)},binary_sha256_text=(n/'binary-sha256.txt').read_text(),source_revisions_text=(n/'source-revisions.txt').read_text())
    if dataset=='rtk-slam':
        p=ref/'control_points.csv';require(sha(p)==cfg['reference_sha256']==ev['reference_sha256'],'survey digest')
        sys.path.insert(0,str(root/'runner-store/eval/official-code'))
        from coords import enu_to_latlon,latlon_to_utm
        rr=list(csv.DictReader(p.open()));require(len(rr)==16,'16 independent survey controls')
        t=np.array([float(x['timestamp']) for x in rr]);g=np.array([[float(x[k]) for k in ('easting','northing','height')] for x in rr])
        ok,cov=coverage(t,l,h,REQ['max_pose_bracket_s']);require(ok.all() and np.all(t>lock),'all heldout survey controls require two trajectories')
        ll=transform_lio(l,t,base,T,R,tr);hh=points(h,t);origin=read(c/'enu_origin.json')
        conv=lambda x:np.array([latlon_to_utm(*enu_to_latlon(v,*origin)) for v in x])
        ll,hh=conv(ll),conv(hh);by={}
        for height in cfg['height_hypotheses_m']:
            gg=g+[0,0,height];groups={'all':pair(ll,hh,gg)}
            for env in sorted({x['env'] for x in rr}):
                mask=np.array([x['env']==env for x in rr]);groups[env]=group(t,ll,hh,gg,mask)
            groups['gnss_quality_event_groups']=quality(out,c,t,ll,hh,gg)
            by[str(height)]=groups
            dest=out/('height-'+str(height));dest.mkdir(exist_ok=True);export_errors(dest,t,ll,hh,gg)
        q.update(reference_sha256=sha(p),coverage=cov,metrics_by_height=by,adjacent_survey_displacement=pair(np.diff(ll,axis=0),np.diff(hh,axis=0),np.diff(g,axis=0)),continuous_truth=False,absolute_vertical_qualified=False)
    else:
        p=ref/'GroundTruth.TXT';f=ref/'rtklib.pos';require(sha(p)==cfg['reference_sha256'] and sha(f)==cfg['rtklib_sha256'],'conditional reference digest')
        pr=root/'runner-store/eval/msn/evidence/run13b2'
        r=read(pr/'evaluation.json');best=r['candidate_ranking'][0];require((best['axis'],best['point'])==('ENU','antenna'),'frozen reference hypothesis')
        raw=traj(pr/'groundtruth_utc_raw.tum');raw[:,1:4]+=np.asarray(best['shift'])
        fdata=np.loadtxt(pr/'rtk_enu.csv',delimiter=',',skiprows=1)
        fixed=fdata[(fdata[:,4]==1)&(fdata[:,0]>=max(a['bag_start_utc'],raw[0,0]))&(fdata[:,0]<=min(a['bag_end_utc'],raw[-1,0])),0]
        require(len(fixed)>100,'reference calibration epochs')
        cal_end=fixed[0]+30.;require(int(np.sum(fixed<=cal_end))==r['rtk_cal_n'],'reference prefix count')
        t=raw[:,0];t=t[(t>max(lock,cal_end))&(t>=max(l[0,0],h[0,0]))&(t<=min(l[-1,0],h[-1,0]))]
        ok,cov=coverage(t,l,h,REQ['max_pose_bracket_s']);require(ok.sum()>100 and ok.mean()>=.95,'heldout paired reference support');t=t[ok]
        g=points(raw,t);ll=transform_lio(l,t,ant,T,R,tr);hh=antenna(h,t,ant-base)
        # Fixed RTK times are a separately declared diagnostic mask, not additional truth.
        ts=fixed[(fixed>max(lock,cal_end))&(fixed>=max(l[0,0],h[0,0]))&(fixed<=min(l[-1,0],h[-1,0]))]
        okf,covf=coverage(ts,l,h,REQ['max_pose_bracket_s']);okf &= interpolate(raw,ts,REQ['max_msn_reference_bracket_s']);covf['common_epochs']=int(okf.sum());covf['common_fraction']=float(okf.mean());ts=ts[okf]
        require(len(ts)>50,'fixed subset support')
        fl=transform_lio(l,ts,ant,T,R,tr);fh=antenna(h,ts,ant-base);fg=points(raw,ts)
        # Canonical aligned reference is generated only inside private evaluator store.
        canonical=pr/'conditional_antenna_enu.tum';np.savetxt(canonical,raw,fmt='%.9f')
        q.update(reference_sha256=sha(p),rtklib_sha256=sha(f),canonical_reference_sha256=sha(canonical),reference_calibration_end_unix_s=float(cal_end),reference_hypothesis=best,reference_origin_conditioned=True,coverage=cov,fixed_epoch_coverage=covf,primary=pair(ll,hh,g),fixed_epoch_diagnostic=pair(fl,fh,fg),quality_groups=quality(out,c,t,ll,hh,g),translation_displacement_rpe={str(lag):rpe(np.round(t*1e9).astype(np.int64),ll,hh,g,lag,.11) for lag in (1,10)},absolute_reference_qualified=False,continuous_truth=False)
        export_errors(out,t,ll,hh,g)
    return q

def i2nav(root,out):
    n=root/'evidence/i2nav-b2';rec=read(n/'execution-receipt.json');require(rec['replay_pass'] and rec['evaluation_pass'] and rec['association_pass'] and rec['heading_locked'],'native i2nav gate')
    b=root/'runner-store'/rec['contract_key'];p=b/'reference/truth_mid360_enu_flu.tum'
    require(sha(p)==REQ['cases']['i2nav-robot']['reference_sha256'],'raw ADIS-derived canonical reference digest')
    g=traj(p);l=traj(n/'lio_local.tum');h=traj(n/'traj_online.txt')
    t=l[(l[:,0]>=max(g[0,0],h[0,0]))&(l[:,0]<=min(g[-1,0],h[-1,0])),0]
    ok,cov=coverage(t,g,h,REQ['max_pose_bracket_s']);require(ok.sum()>=10800 and ok.mean()>=.95,'dense paired support');t=t[ok]
    truth=points(g,t);lp=points(l,t);hp=points(h,t);early=t<=t[0]+REQ['fit_prefix_s']
    R,L,lf=fit_yaw(lp[early],truth[early]);S,H,hf=fit_yaw(hp[early],truth[early]);_,D,hc=fit_yaw(hp[early],truth[early],False)
    ll=lp@R+L;hh=hp@S+H;ch=hp+D;hold=~early;tt=np.round(t[hold]*1e9).astype(np.int64)
    export_errors(out,t[hold],ll[hold],hh[hold],truth[hold])
    audit=read(n/'association_audit.json');runtime=read(n/'runtime.json')
    require(set(audit['counts'])=={'LioAbsolute:buffered','OEM7_position:buffered'} and min(audit['counts'].values())>0,'actual i2Nav GNSS/LIO factors only')
    return dict(native_receipt=rec,reference_type='dense_adis_derived_local',reference_independent=None,reference_sha256=sha(p),canonical_reference_sha256=sha(p),source_contract_key=rec['contract_key'],source_manifest_sha256=sha(b/'bundle-manifest.json'),lio_sha256=sha(n/'lio_local.tum'),hf_sha256=sha(n/'traj_online.txt'),calibration_sha256=sha(b/'calibration.json'),adapter_params_sha256=sha(n/'adapter_params.yaml'),runtime_rate=runtime['rate'],map_enabled=False,native_factors=audit['counts'],exact_callbacks=None,coverage=cov,fit_count=int(early.sum()),heldout_count=int(hold.sum()),alignment={'lio':lf,'hf':hf,'hf_translation_only':hc,'fit_s':20},primary=pair(ll[hold],hh[hold],truth[hold]),causal_hf_companion=pair(ll[hold],ch[hold],truth[hold]),translation_displacement_rpe={str(lag):rpe(tt,ll[hold],hh[hold],truth[hold],lag,.11) for lag in (1,10)},absolute_reference_qualified=False,quality_groups_historical=read(n/'quality_accuracy.json'),continuity={'lio':continuity(l),'hf':continuity(h)},binary_sha256_text=(n/'binary-sha256.txt').read_text(),source_revisions_text=(n/'source-revisions.txt').read_text(),recovery=read(n/'cache-receipt.json'))
def main():
    p=argparse.ArgumentParser();p.add_argument('--dataset',choices=REQ['cases'],required=True);p.add_argument('--root',type=pathlib.Path,default=pathlib.Path.cwd());p.add_argument('--out',type=pathlib.Path,required=True);a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    q=i2nav(a.root,a.out) if a.dataset=='i2nav-robot' else native_b1(a.root,a.dataset,a.out)
    q.update(experiment_id=REQ['experiment_id'],dataset=a.dataset,sequence=REQ['cases'][a.dataset]['sequence'],status='native_paired_evaluated',native_rerun=True,promotion=False,algorithm_tuning=False,run_id=os.getenv('GITHUB_RUN_ID'),revision=os.getenv('GITHUB_SHA'),evaluator_sha256=sha(HERE/'paired.py'))
    write(a.out/'result.json',q)
    print(a.dataset,'native paired evaluation complete',flush=True)
if __name__=='__main__':main()
