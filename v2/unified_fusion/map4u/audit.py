"""Frozen Map-4T independent survey evaluation and recovery-event audit.
No query survey enters any replay or map-generation job."""
import sys,csv,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from georef import fit,apply,metric,interp,ns,enu,sidecar
from geom_assets import verify_tape,sha
from contracts import read,write
sys.path.insert(0,str(H.parent/'map0'))
from coordinate_eval import enu_to_latlon,latlon_to_utm
BASE=np.array([-.073,-.023,-.172]);ANT=np.array([.023,-.023,.09])
def tr(p):
    rows=[l.split() for l in p.open() if l.strip()]
    t=np.array([ns(x[0]) for x in rows],np.int64);a=np.array([list(map(float,x[1:])) for x in rows])
    assert a.shape==(len(t),7) and len(a)>1 and np.isfinite(a).all() and np.all(np.diff(t)>0)
    assert np.max(abs(np.linalg.norm(a[:,3:],axis=1)-1))<1e-6
    return t,a
def fixed_frame(run):
    d=run/'arm/run';L=(d/'heading_alignment.txt').read_text().splitlines();lock,yaw,rmse,span=map(float,L[0].split());T=np.array([list(map(float,x.split())) for x in L[1:]])
    assert T.shape==(4,4) and np.max(abs(T[:3,:3]-Rotation.from_euler('z',yaw).as_matrix()))<1e-10 and rmse<=.2 and span>=5
    o=read(d/'enu_origin.json');t,P=tr(d/'hf_local.tum');gt,Q=tr(d/'traj_online.txt');i=np.searchsorted(t,gt)
    assert np.all(i<len(t)) and np.array_equal(t[i],gt)
    base=P[i,:3]+Rotation.from_quat(P[i,3:]).apply(BASE)
    parity=float(np.max(abs(apply(T,base)-Q[:,:3])));assert parity<2e-7
    assert len(gt)==read(d/'adapter_summary.json')['global_samples']
    return dict(lock_ns=ns(L[0].split()[0]),yaw_rad=yaw,fit_rmse_m=rmse,span_m=span,T=T,origin=o,global_t=gt,global_pose=Q,parity_m=parity)
def to_utm(x,origin,datum=48.22):
    # Frozen official evaluator convention: offset on ENU up before conversion,
    # not fitted to any query truth.
    a=np.asarray(x,float).copy();a[:,2]-=datum
    return np.array([latlon_to_utm(*enu_to_latlon(y,*origin)) for y in a])
def eval_track(t,P,times,T,origin,base=True):
    i,x,Q=interp(t,P,times)
    if base:x+=Q.apply(BASE)
    return i,to_utm(apply(T,x),origin)
def score(tape,h,g,official,intake,out,variants=()):
    m=verify_tape(tape,'stadtgarten_seq2');meta=read(intake/'report.json');assert sha(official)==meta['survey']['official_hashes']['stadtgarten_seq2']
    r=read(h/'report.json');s=read(g/'report.json');assert r['local_mechanism_pass'] and s['local_mechanism_pass'] and s['gnss_mechanism_pass']
    assert r['source_manifest_sha256']==s['source_manifest_sha256']==sha(tape/'source-manifest.json')
    assert all(r['input_fingerprints'][k]==s['input_fingerprints'][k] for k in ('/livox/imu','/lio/odom'))
    ht,hP=tr(h/'arm/run/hf_local.tum');lt,lP=tr(h/'arm/run/lio_local.tum');gt,gP=tr(g/'arm/run/hf_local.tum')
    assert np.array_equal(ht,gt) and sha(g/'arm/run/lio_local.tum')==sha(h/'arm/run/lio_local.tum')
    z=fixed_frame(g);assert np.max(abs(hP[ht<z['lock_ns'],:3]-gP[gt<z['lock_ns'],:3]))<.03
    # Same G causal motion-heading transform applied to H. For LIO->H
    # odom binding use pre-lock shared sensor poses only, no external truth.
    cut=(lt>=ht[0])&(lt<z['lock_ns']-1_000_000_000)
    tt=lt[cut];ii,hx,_=interp(ht,hP,tt);lx=lP[cut,:3][ii];B,rank=fit(lx,hx)
    assert len(ii)>=100 and rank>1 and metric(apply(B,lx)-hx)['xyz_rmse_m']<.15
    rows=list(csv.DictReader(official.open()));times=np.array([ns(a['timestamp']) for a in rows],np.int64);assert len(rows)==meta['survey']['query']['count']==19
    assert times.min()>z['lock_ns'];truth=np.array([[float(a[k]) for k in ('easting','northing','height')] for a in rows])
    arms={}
    for name,t,P,T,base,origin in [('LIO',lt,lP,z['T']@B,True,z['origin']),('H',ht,hP,z['T'],True,z['origin']),('G-native',z['global_t'],z['global_pose'],np.eye(4),False,z['origin'])]:
        ix,xyz=eval_track(t,P,times,T,origin,base);arms[name]=(ix,xyz)
    for root in variants:
        v=read(root/'report.json');assert v['input_fingerprints']==s['input_fingerprints'] and v['map_factors']==0
        f=fixed_frame(root);assert abs(f['lock_ns']-z['lock_ns'])<=1_000_000_000
        ix,xyz=eval_track(f['global_t'],f['global_pose'],times,np.eye(4),f['origin'],False);arms[read(root/'variant.json')['variant']]=(ix,xyz)
    common=sorted(set.intersection(*(set(ix.tolist()) for ix,x in arms.values())));assert len(common)>=15
    st,v=sidecar(tape/'gnss_sidecar.txt');fixed=st[v[:,3]==4];gap=np.diff(fixed);k=int(np.argmax(gap));ga,gb=int(fixed[k]),int(fixed[k+1])
    result={}
    runtime_steps={}
    for name,root in [('H',h),('G-native',g)]+[(read(v/'variant.json')['variant'],v) for v in variants]:
        te,pa=tr(root/'arm/run/hf_local.tum');delta=np.linalg.norm(np.diff(pa[:,:3],axis=0),axis=1);ix=np.flatnonzero((te[1:]>=gb)&(te[1:]<=gb+5_000_000_000));assert len(ix)>30
        mx=ix[np.argmax(delta[ix])];runtime_steps[name]=dict(max_step_m=float(delta.max()),max_step_first_5s_after_longest_gap_m=float(delta[mx]),max_step_epoch_ns=int(te[mx+1]),factor_count=read(root/'report.json')['actual_factors'],heading_locked=read(root/'report.json')['heading_locked'])
    for name,(ix,xyz) in arms.items():
        a={int(j):p for j,p in zip(ix,xyz)};pred=np.array([a[k] for k in common]);d=pred-truth[common];t=times[common]
        masks={'all':np.ones(len(common),bool),'inside_longest_fixed_gap':(t>ga)&(t<gb),'after_longest_gap':t>=gb}
        result[name]=dict(metrics={k:metric(d[m]) if m.any() else None for k,m in masks.items()},points=[dict(point_id=rows[i]['point_id'],source_ns=int(times[i]),enu_utm_xyz=pred[j].tolist(),error_m=d[j].tolist()) for j,i in enumerate(common)])
    write(out/'report.json',dict(stage='Map-4U-Seq2-sparse-paired',source_manifest_sha256=sha(tape/'source-manifest.json'),official_query_sha256=sha(official),common_control_count=len(common),unassociated_control_ids=[a['point_id'] for i,a in enumerate(rows) if i not in common],native_heading_lock_ns=z['lock_ns'],native_heading_fit_rmse_m=z['fit_rmse_m'],native_global_export_parity_m=z['parity_m'],same_startup_causal_G_anchor_for_H_and_LIO=True,LIO_prelock_binding=B.tolist(),LIO_prelock_binding_metric=metric(apply(B,lx)-hx),LIO_prelock_binding_count=len(ii),source_largest_fixed_gap_ns=[ga,gb],datum_offset_m=48.22,arms=result,runtime_steps=runtime_steps,no_query_fit=True,GNSS_covariance_qualified=False,formal_accuracy=False,promotion=False))
def recovery(tape,h,g,out):
    verify_tape(tape,'stadtgarten_seq2');z=fixed_frame(g);d=g/'arm/run';t,P=tr(d/'hf_local.tum');ht,hP=tr(h/'arm/run/hf_local.tum');lt,lP=tr(d/'lio_local.tum');assert np.array_equal(t,ht)
    gt,v=sidecar(tape/'gnss_sidecar.txt');f=gt[v[:,3]==4];gap=np.diff(f);ks=np.flatnonzero(gap>1_000_000_000)
    pairs=list(csv.DictReader((d/'c1_gnss_pairs.csv').open()));events=list(csv.DictReader((d/'events.csv').open()));s=read(d/'adapter_summary.json');assert len(pairs)==s['gnss_submitted'] and all(int(x['submitted'])==1 for x in pairs)
    ps=np.array([ns(a['timestamp']) for a in pairs],np.int64);raw=np.array([int(a) for a in (d/'gnss_received_ns.txt').open()]);assert len(raw)==s['gnss_seen'] and s['gnss_seen']==s['gnss_waiting']+s['gnss_admitted']+s['gnss_rejected']
    assert s['gnss_admitted']==s['gnss_matched']+s['gnss_pending_at_shutdown']+8 # observed aggregate unmatched; do not assign cause without trace
    step=np.linalg.norm(np.diff(P[:,:3],axis=0),axis=1);hs=np.linalg.norm(np.diff(hP[:,:3],axis=0),axis=1);k=int(np.argmax(step));epoch=int(t[k+1])
    rows=[]
    for j in ks:
        a,b=int(f[j]),int(f[j+1]);m=(t[1:]>=b)&(t[1:]<=b+5_000_000_000);ii=np.flatnonzero((ps>=b-1000)&(ps<=b+5_000_000_000))
        if not m.any():continue
        k2=np.flatnonzero(m)[np.argmax(step[m])]
        rows.append(dict(gap_s=(b-a)/1e9,before_ns=a,return_ns=b,first_factor_ns=int(ps[ii[0]]) if len(ii) else None,max_G_step_m=float(step[k2]),max_step_epoch_ns=int(t[k2+1]),same_epoch_H_step_m=float(hs[k2]),first_5s_factors=len(ii),first_innovation_m=float(np.linalg.norm(np.array([float(pairs[ii[0]][c]) for c in ('gx','gy','gz')])-np.array([float(pairs[ii[0]][c]) for c in ('hx','hy','hz')]))) if len(ii) else None))
    ix=np.flatnonzero(abs(ps-epoch)<=500_000_000)
    near=[dict(source_ns=int(ps[i]),process_ns=ns(pairs[i]['process_t']),innovation_m=float(np.linalg.norm(np.array([float(pairs[i][a]) for a in ('gx','gy','gz')])-np.array([float(pairs[i][a]) for a in ('hx','hy','hz')]))),sigma_m=[float(pairs[i][a]) for a in ('sx','sy','sz')]) for i in ix]
    write(out/'report.json',dict(stage='Map-4U-GNSS-recovery-diagnosis',summary=s,actual_postlock_factor_count=len(pairs),prelock_matched_not_submitted=s['gnss_matched']-s['gnss_submitted'],admitted_not_matched_or_pending=s['gnss_admitted']-s['gnss_matched']-s['gnss_pending_at_shutdown'],max_step=dict(epoch_ns=epoch,G_m=float(step[k]),H_m=float(hs[k]),G_horizontal_m=float(np.linalg.norm(P[k+1,:2]-P[k,:2])),nearest_factors=near),recovery_windows=rows,no_causal_claim_from_timestamp_alone=True,query_truth_read=False,formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*args=sys.argv[1:];p=list(map(Path,args))
    if mode=='score':score(*p[:6],variants=p[6:])
    elif mode=='recovery':recovery(*p)
    else:raise ValueError(mode)
