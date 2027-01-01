"""Causal publication-only SE(3) correction limiting from actual HF odom/world
receipts. No input feedback, no graph modification, no claim of live deployment."""
import sys,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4u'))
from audit import tr,fixed_frame,eval_track,BASE
sys.path.insert(0,str(H.parent/'map4s'))
from georef import metric,ns,sidecar
from geom_assets import verify_tape,sha
from contracts import read,write
def pose_steps(t,P):
    d=np.linalg.norm(np.diff(P[:,:3],axis=0),axis=1);j=int(np.argmax(d))
    return dict(samples=len(t),max_step_m=float(d[j]),max_step_epoch_ns=int(t[j+1]),max_gap_s=float(np.diff(t).max()/1e9),p99_step_m=float(np.quantile(d,.99)))
def compose_audit(root):
    d=root/'arm/run';t,P=tr(d/'hf_local.tum');o,Q=tr(d/'hf_odom.tum');w,X=tr(d/'hf_world_odom.tum')
    assert np.array_equal(t,o) and np.array_equal(t,w)
    R=Rotation.from_quat(P[:,3:]);S=Rotation.from_quat(Q[:,3:]);U=Rotation.from_quat(X[:,3:])
    errp=float(np.max(abs(U.apply(Q[:,:3])+X[:,:3]-P[:,:3])));errr=float((R.inv()*U*S).magnitude().max());assert errp<3e-7 and errr<1e-7
    return t,P,Q,X,dict(world_imu=pose_steps(t,P),odom_imu=pose_steps(o,Q),world_odom_transform=pose_steps(w,X),closure_max_position_m=errp,closure_max_rotation_rad=errr)
def limit(t,target,odom,max_v,max_deg):
    # One causal recursion at each actual published epoch; use local odom
    # increments and bound global correction at current base position.
    R=Rotation.from_quat(target[:,3:]);O=Rotation.from_quat(odom[:,3:]);op=odom[:,:3]+O.apply(BASE)
    sm=np.empty_like(target);sm[0]=target[0];P=target[0,:3].copy();Q=R[0];cs=[];rs=[]
    for i in range(1,len(t)):
        dt=(int(t[i])-int(t[i-1]))/1e9;assert dt>0
        dp=O[i-1].inv().apply(op[i]-op[i-1]);dq=O[i-1].inv()*O[i]
        p=P+Q.apply(dp);q=Q*dq
        delta=target[i,:3]-p;norm=np.linalg.norm(delta);correction=delta*min(1.,max_v*dt/max(norm,1e-12))
        dr=(q.inv()*R[i]).as_rotvec();ang=np.linalg.norm(dr);corr_r=dr*min(1.,np.deg2rad(max_deg)*dt/max(ang,1e-12))
        P=p+correction;Q=q*Rotation.from_rotvec(corr_r);sm[i]=np.r_[P,Q.as_quat()];cs.append(float(np.linalg.norm(correction)/dt));rs.append(float(np.degrees(np.linalg.norm(corr_r))/dt))
    assert max(cs)<=max_v+1e-9 and max(rs)<=max_deg+1e-9
    lag=np.linalg.norm(sm[:,:3]-target[:,:3],axis=1)
    return sm,dict(max_translation_correction_mps=max(cs),max_rotation_correction_degps=max(rs),raw_global_lag_p95_m=float(np.quantile(lag,.95)),raw_global_lag_max_m=float(lag.max()),raw_global_lag_terminal_m=float(lag[-1]))
def run(seq,tape,official,intake,out,*roots):
    m=verify_tape(tape,'stadtgarten_'+seq);meta=read(intake/'report.json')
    assert sha(official)==meta['survey']['official_hashes']['stadtgarten_'+seq]
    raw_t,v=sidecar(tape/'gnss_sidecar.txt');f=raw_t[v[:,3]==4];k=int(np.argmax(np.diff(f)));gap=[int(f[k]),int(f[k+1])]
    out.mkdir(parents=True,exist_ok=True);result={}
    for root in roots:
        r=read(root/'report.json');assert r['source_manifest_sha256']==sha(tape/'source-manifest.json') and r['heading_locked']
        name=read(root/'variant.json')['variant'] if (root/'variant.json').exists() else 'G-native'
        t,P,Q,W,a=compose_audit(root);z=fixed_frame(root);gt=z['global_t'];g=z['global_pose'];idx=np.searchsorted(t,gt);assert np.array_equal(t[idx],gt)
        tracks={'raw':g};limits={}
        for vel in (.25,.50):
            n='limited_'+str(vel);x,b=limit(gt,g,Q[idx],vel,5.);tracks[n]=x;limits[n]=b
            np.savetxt(out/(name+'-'+n+'.tum'),np.column_stack((gt/1e9,x)),fmt='%.9f')
        # Only now read independent survey controls, never used by recursion.
        rows=list(csv.DictReader(official.open()));tt=np.array([ns(x['timestamp']) for x in rows],np.int64);truth=np.array([[float(x[k]) for k in ('easting','northing','height')] for x in rows])
        metrics={}
        for n,x in tracks.items():
            i,y=eval_track(gt,x,tt,np.eye(4),z['origin'],False);assert len(i)>10
            dd=np.linalg.norm(np.diff(x[:,:3],axis=0),axis=1);jj=np.flatnonzero((gt[1:]>=gap[1])&(gt[1:]<gap[1]+5_000_000_000))
            metrics[n]=dict(**pose_steps(gt,x),control_ids=[rows[j]['point_id'] for j in i],control_rmse=metric(y-truth[i]),first5s_after_gap_max_step_m=float(dd[jj].max()) if len(jj) else None,**limits.get(n,{}))
        assert all(q['control_ids']==metrics['raw']['control_ids'] for q in metrics.values())
        result[name]=dict(actual_frame_audit=a,global_publication_shadow=metrics)
    write(out/'report.json',dict(stage='Map-4V-publication-shadow',sequence=seq,source_manifest_sha256=sha(tape/'source-manifest.json'),survey_sha256=sha(official),largest_fixed_gap_ns=gap,variants=result,raw_graph_and_odom_unchanged=True,no_query_fit=True,shadow_not_ros_runtime=True,formal_accuracy=False,promotion=False))
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
