"""Compare pure LIO and actual H/G/M tracks with a single H-derived early
yaw/translation alignment, on post-init disjoint official reference epochs.
Report diagnostic scope until reference frame/independence is certified."""
import json,math,sys,tempfile
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
import audit_pair as a
sys.path.insert(0,str(U/'map5h'));import seeded_match as sm
def yaw_fit(x,y):
    u=x-x.mean(0);v=y-y.mean(0);theta=math.atan2(float(np.sum(u[:,0]*v[:,1]-u[:,1]*v[:,0])),float(np.sum(u[:,:2]*v[:,:2])))
    R=Rotation.from_euler('z',theta).as_matrix();T=np.eye(4);T[:3,:3]=R;T[:3,3]=y.mean(0)-R@x.mean(0);return T
def score(h,g,c,n,out):
    out.mkdir(parents=True,exist_ok=True)
    for k,r in [('H',h),('G-native',g)]:a.lock('map5R-FPV2-'+k+'-HF-control',r,U/'map5st/INPUT_LOCK.json')
    for k,r in [('campus',c),('north',n)]:a.lock('map5T-FPV2-'+k+'-M-HF-map-diagnostic',r)
    roots=[x/'arm' for x in (h,g,c,n)];qs=[a.read(x/'input.json') for x in roots]
    assert all(all(b[k]==qs[0][k] for k in (a.I,a.L)) for b in qs)
    Ht,Gt,Ct,Nt=[a.track(x/'run/hf_local.tum') for x in roots];L=a.track(roots[0]/'run/lio_local.tum')
    assert all(np.array_equal(Ht[:,0],x[:,0]) for x in (Gt,Ct,Nt))
    assert all(np.array_equal(L,a.track(x/'run/lio_local.tum')) for x in roots[1:])
    # All HF local arms use same initialization; establish LIO-to-H pose from
    # first shared state epoch, independent of later reference or map results.
    t0=float(Ht[0,0]);l0=a.at(L,t0);assert l0 is not None
    B=a.pose(Ht[0,1:])@np.linalg.inv(l0)
    end_gnss=qs[1][a.G]['header_ns'][-1]/1e9
    arms=('pure_LIO','HF_H','HF_G_native','HF_M_campus','HF_M_north');tracks=(L,Ht,Gt,Ct,Nt)
    with tempfile.TemporaryDirectory() as td:
        rt,rv,_=sm.fetch_reference('FPV2-transition',Path(td),out)
        start=max(math.ceil(t0),math.ceil(int(rt[0])/1e9));end=min(int(Ht[-1,0]),int(rt[-1]/1e9))
        # 0..30 s solely calibrate H to official reference; no later fitting.
        # Common scoring excludes fit window; no per-arm alignment or scale.
        train=[];test=[]
        for t in range(start,end+1):
            ref,_=sm.ref_pose(rt,rv,t*10**9,np.zeros(3))
            p=[a.at(z,t) for z in tracks]
            if ref is None or any(z is None for z in p):continue
            p[0]=B@p[0]
            rr=dict(t=t,ref=ref,poses=p)
            (train if t<start+30 else test).append(rr)
        rep=dict(stage='completed',scope='official reference trajectory frame and independence not independently certified; common initial yaw alignment, not formal accuracy',formal_accuracy=False,promotion=False,reference_used_only_posthoc=True,alignment_training_s=[start,start+30],training_samples=len(train),heldout_samples=len(test),GNSS_end_s=end_gnss,common_sensor_CDR_exact=True,common_HF_epochs=len(Ht))
        if len(train)>=10 and len(test)>=20:
            x=np.array([z['poses'][1][:3,3] for z in train]);y=np.array([z['ref'][:3,3] for z in train]);span=float(np.max(np.linalg.norm(x[:,:2]-x[0,:2],axis=1)));rep['training_horizontal_span_m']=span
            if span>=5:
                T=yaw_fit(x,y);rep['T_reference_H_world']=T.tolist()
                errors={k:{'all':[],'post_GNSS':[],'pre_GNSS':[]} for k in arms};rr=[]
                for z in test:
                    vals={}
                    for k,P in zip(arms,z['poses']):
                        e=((T@P)[:3,3]-z['ref'][:3,3]).tolist();errors[k]['all'].append(e);errors[k]['post_GNSS' if z['t']>end_gnss else 'pre_GNSS'].append(e);vals[k]=e
                    rr.append(dict(epoch_s=z['t'],errors_xyz_m=vals))
                rep['metrics']={k:{name:a.metric(v) for name,v in e.items() if v} for k,e in errors.items()};rep['training_H_residual']=a.metric(x@T[:3,:3].T+T[:3,3]-y)
                a.write(out/'score-rows.json',rr)
            else:rep['score_blocker']='insufficient early alignment excitation'
        else:rep['score_blocker']='insufficient common reference timestamps'
        a.write(out/'report.json',rep);print(json.dumps(rep),flush=True)
if __name__=='__main__':score(*map(Path,sys.argv[1:]))
