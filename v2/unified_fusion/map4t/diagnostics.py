"""Map-4T: repaired sidecar accounting and source-only georeference diagnosis.
Never changes the Map-4S global admission threshold or reads query reference."""
import sys,csv,collections
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import *
from geom_assets import verify_tape,sha
COUNTS={'stadtgarten_seq1':(16029,16028,8720),'stadtgarten_seq2':(8769,8768,3541)}
def timeline(seq,tape,out):
    m=verify_tape(tape,seq);p=tape/'gnss_sidecar.txt'
    lines=p.read_text().splitlines();headers=[l for l in lines if l.lstrip().startswith('#')];blank=sum(not l.strip() for l in lines)
    assert headers==['# timestamp lat lon height status blt_std'] and blank==0
    t,v=sidecar(p);f=np.flatnonzero(v[:,3]==4)
    assert (len(lines),len(t),len(f))==COUNTS[seq] and sha(p)==m['input']['gnss_sidecar_sha256']
    assert len(lines)==len(t)+len(headers)+blank
    groups=np.split(f,np.flatnonzero((np.diff(f)>1)|(np.diff(t[f])>300_000_000))+1)
    z=dict(stage='Map-4T-GNSS-timeline',sequence=seq,sidecar_sha256=sha(p),raw_lines=len(lines),header_lines=len(headers),blank_lines=blank,observations=len(t),fixed=len(f),status_counts=dict(collections.Counter(str(int(x)) for x in v[:,3])),fixed_runs=[dict(count=len(g),start_ns=int(t[g[0]]),end_ns=int(t[g[-1]]),start_s=float((t[g[0]]-t[0])/1e9),duration_s=float((t[g[-1]]-t[g[0]])/1e9)) for g in groups],max_fixed_gap_s=float(np.max(np.diff(t[f]))/1e9),blt_std_not_covariance=True,measurement_only=True,actual_HF_admission=False,promotion=False)
    write(out/'report.json',z);return z
def window_metrics(t,x,y,T,width=200):
    start=t[0];n=(t-start)//(width*NS)
    return [dict(start_s=int(k*width),end_s=int((k+1)*width),**metric(apply(T,x[n==k])-y[n==k])) for k in np.unique(n)]
def robust_fit(x,y):
    # Fixed training-only 0.25m Huber IRLS; never discard a heldout epoch.
    T,_=fit(x,y)
    for _ in range(25):
        r=np.linalg.norm(apply(T,x)-y,axis=1);w=np.minimum(1.,.25/np.maximum(r,1e-12));w/=w.sum()
        a=(x*w[:,None]).sum(0);b=(y*w[:,None]).sum(0)
        U,S,V=np.linalg.svd(((x-a)[:,:2]*w[:,None]).T@(y-b)[:,:2]);R=np.eye(3);R[:2,:2]=V.T@np.diag([1,np.linalg.det(V.T@U.T)])@U.T
        T=np.eye(4);T[:3,:3]=R;T[:3,3]=b-R@a
    return T
def geo(tape,previous,official,out):
    m=verify_tape(tape,'stadtgarten_seq1');old=read(previous/'report.json');assert old['source_manifest_sha256']==sha(tape/'source-manifest.json') and not old['georef_candidate_qualified']
    assert sha(official)=='81111d6507ab27b5a4095ddf7af0972f64b6636cd3aa55c380daa74e948b827c'
    t,P=load_track(tape/'local.txt');gt,v=sidecar(tape/'gnss_sidecar.txt');c=read(tape/'calibration.json')
    f=np.flatnonzero(v[:,3]==4);j,x,Q=interp(t,P,gt[f]);f=f[j];x+=Q.apply(c['t_imu_antenna_m']);g=gt[f];y=enu(v[f,:3],v[0,:3]);n=int(.6*len(f))
    T,rank=fit(x[:n],y[:n]);a=metric(apply(T,x[:n])-y[:n]);b=metric(apply(T,x[n:])-y[n:])
    assert len(f)==8411 and abs(a['xyz_rmse_m']-old['GNSS_ENU']['train']['xyz_rmse_m'])<1e-8 and abs(b['xyz_rmse_m']-old['GNSS_ENU']['heldout']['xyz_rmse_m'])<1e-8
    robust=robust_fit(x[:n],y[:n]);rtrain=metric(apply(robust,x[:n])-y[:n]);rheld=metric(apply(robust,x[n:])-y[n:])
    d=apply(T,x)-y;worst=np.argsort(np.linalg.norm(d,axis=1))[-10:][::-1]
    # Fixed physical windows; separately assessed, not a way to requalify the global map.
    prefixes=[]
    for span in (60,120,300,600):
        ix=np.flatnonzero(g-g[0]<=span*NS);k=int(.6*len(ix));p=fit_metric(x,y,ix[:k],ix[k:]);prefixes.append(dict(source_prefix_s=span,**p))
    regions=[]
    for lo,hi in ((0,600),(600,1200),(1200,1800)):
        ix=np.flatnonzero((g-g[0]>=lo*NS)&(g-g[0]<hi*NS));k=int(.6*len(ix));regions.append(dict(start_s=lo,end_s=hi,**fit_metric(x,y,ix[:k],ix[k:])))
    # Gross receiver jumps: association-independent chord discrepancy over consecutive fixed epochs.
    consecutive=(np.diff(f)==1)&(np.diff(g)<=300_000_000)
    gn=np.linalg.norm(np.diff(y[:,:2],axis=0),axis=1);ln=np.linalg.norm(np.diff(x[:,:2],axis=0),axis=1)
    k=np.flatnonzero(consecutive);largest=k[np.argsort(abs(gn[k]-ln[k]))[-10:][::-1]]
    # Independent source survey (original heldout ids stay held out).
    rows=list(csv.DictReader(official.open()));ii,sx,SQ=interp(t,P,[ns(z['timestamp']) for z in rows]);sx+=SQ.apply(c['t_imu_base_m'])
    ids=[rows[k]['point_id'] for k in ii];sy=np.array([[float(rows[k][v]) for v in ('easting','northing','height')] for k in ii]);st=np.array([ns(rows[k]['timestamp']) for k in ii],np.int64)
    sf=np.array([i for i,z in enumerate(ids) if z in old['survey_UTM']['fit_ids']],int);sh=np.array([i for i,z in enumerate(ids) if z in old['survey_UTM']['heldout_ids']],int)
    assert len(sf)==len(sh)==18 and len(set(sf)&set(sh))==0
    S,_=fit(sx[sf],sy[sf]);sa=metric(apply(S,sx[sf])-sy[sf]);sb=metric(apply(S,sx[sh])-sy[sh])
    assert abs(sb['xyz_rmse_m']-old['survey_UTM']['heldout']['xyz_rmse_m'])<1e-8
    z=dict(stage='Map-4T-source-georef-diagnosis',source_manifest_sha256=sha(tape/'source-manifest.json'),source_control_sha256=sha(official),original=dict(train=a,heldout=b,rank=rank),robust_training_only=dict(train=rtrain,heldout=rheld,T_target_map=robust.tolist(),would_pass_original_gate=rtrain['xyz_rmse_m']<=.25 and rheld['xyz_rmse_m']<=.30),residual_by_source_time=window_metrics(g,x,y,T),fixed_prefix_screens=prefixes,independent_region_screens=regions,worst_fixed_residuals=[dict(epoch_ns=int(g[k]),from_first_fixed_s=float((g[k]-g[0])/NS),residual_m=d[k].tolist(),blt_std=float(v[f[k],4])) for k in worst],largest_consecutive_fixed_chord_disagreements=[dict(epoch_ns=int(g[k+1]),dt_s=float((g[k+1]-g[k])/NS),receiver_chord_m=float(gn[k]),lio_chord_m=float(ln[k])) for k in largest],survey=dict(train=sa,heldout=sb,heldout_residuals=[dict(point_id=ids[k],epoch_ns=int(st[k]),residual_m=(apply(S,sx[k:k+1])-sy[k:k+1])[0].tolist()) for k in sh]),global_map_admission=False,local_regions_diagnostic_only=True,query_reference_read=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',z);return z
if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='timeline':timeline(args[0],*map(Path,args[1:]))
    elif mode=='geo':geo(*map(Path,args))
    else:raise ValueError(mode)
