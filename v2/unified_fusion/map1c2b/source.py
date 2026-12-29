"""Independent startup registration and geometric uncertainty diagnostics.
Historical recorded LIO/Clouds only; no truth, GNSS or HF access. Covariance
models are candidate diagnostics, never an admitted factor covariance.
"""
import csv, hashlib, json, math, os, sys, urllib.request
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map0'))
from audit_construction import LOCK,ck,fetch,read,sha,write,pcd
def metadata(names,out):
    v={}
    for n in names:
        x=LOCK['artifacts'][n]
        u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
        with urllib.request.urlopen(urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as f:m=json.load(f)
        assert (m['id'],m['name'],m['workflow_run']['id'],m['digest'],m['size_in_bytes'])==(x['id'],x['name'],x['run'],x['digest'],x['bytes']) and not m['expired']
        v[n]=dict(id=m['id'],name=m['name'],run=m['workflow_run']['id'],digest=m['digest'],bytes=m['size_in_bytes'])
    write(out,v)
def scan(p):
    with p.open('rb') as f:
        h={}
        while True:
            q=f.readline();assert q and len(q)<1024
            v=q.decode('ascii').split()
            if v and not v[0].startswith('#'):h[v[0]]=v[1:]
            if v[:1]==['DATA']:break
        fields=h['FIELDS'];n=len(fields)
        assert fields in (['x','y','z'],['x','y','z','intensity']) and h['DATA']==['binary']
        assert h['SIZE']==['4']*n and h['TYPE']==['F']*n and h.get('COUNT',['1']*n)==['1']*n
        payload=f.read();assert len(payload)==int(h['POINTS'][0])*n*4
    x=np.frombuffer(payload,dtype='<f4').reshape(-1,n)[:,:3].astype(float)
    assert len(x)>=100 and np.isfinite(x).all()
    return x
def pose(v):
    v=np.array(v,float);assert v.shape==(7,) and np.isfinite(v).all() and abs(np.linalg.norm(v[3:])-1)<1e-5
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3];return T
def apply(T,p):return p@T[:3,:3].T+T[:3,3]
def delta(T,d):
    T=T.copy();T[:3,:3]=T[:3,:3]@Rotation.from_rotvec(d[:3]).as_matrix();T[:3,3]+=d[3:];return T
def ds(x,s=.25):
    # One representative per deterministic source voxel; no repeated points across splits.
    _,i=np.unique(np.floor(x/s).astype(np.int64),axis=0,return_index=True)
    return x[np.sort(i)]
def stats(x):
    a=np.array(x,float);assert len(a) and np.isfinite(a).all()
    return dict(n=len(a),min=float(a.min()),median=float(np.median(a)),p95=float(np.quantile(a,.95)),max=float(a.max()),rms=float(np.sqrt(np.mean(a*a))))
class Map:
    def __init__(self,p):
        self.x=scan(p);self.k=cKDTree(self.x)
        # Precompute local planar normals once; no query/reference used.
        d,idx=self.k.query(self.x,k=12,workers=2)
        q=self.x[idx];self.center=q.mean(axis=1);q=q-self.center[:,None,:]
        v,u=np.linalg.eigh(np.einsum('nki,nkj->nij',q,q)/12.)
        self.n=u[:,:,0];self.ok=(d[:,-1]<.65)&(v[:,1]>1e-6)&(v[:,0]<.15*v[:,1])
    def rows(self,p,T):
        z=apply(T,p);d,i=self.k.query(z,k=1,workers=2)
        keep=(d<.5)&self.ok[i];n=self.n[i[keep]];b=p[keep]
        r=np.einsum('ij,ij->i',n,z[keep]-self.center[i[keep]])
        J=np.column_stack((np.cross(b,n@T[:3,:3]),n))
        return keep,J,r
def eig(J):
    S=np.array([.1,.1,.1,1.,1.,1.]);A=J*S
    v=np.linalg.eigvalsh(A.T@A/max(1,len(A)))
    return v
def good(J):
    if len(J)<80:return False
    v=eig(J);return v[0]>1e-8 and v[0]/v[-1]>1e-4
def estimate(m,x,T,it=10):
    T=T.copy()
    for _ in range(it):
        k,J,r=m.rows(x,T)
        if not good(J):raise ValueError('rank/planarity support')
        w=np.minimum(1.,.10/np.maximum(np.abs(r),1e-12));A=J.T@(w[:,None]*J)
        d=-np.linalg.solve(A,J.T@(w*r));T=delta(T,d)
        if np.linalg.norm(d)<1e-6:break
    k,J,r=m.rows(x,T)
    if not good(J):raise ValueError('final rank/planarity support')
    return T,dict(n=int(k.sum()),fraction=float(k.mean()),plane_rms=float(np.sqrt(np.mean(r*r))),scaled_information_eigenvalues=eig(J).tolist())
def selftest():
    rng=np.random.default_rng(91)
    x=rng.normal(size=(200,3));n=rng.normal(size=(200,3));n/=np.linalg.norm(n,axis=1)[:,None]
    T=np.eye(4);T[:3,:3]=Rotation.from_rotvec([.2,-.1,.3]).as_matrix();T[:3,3]=[.3,.2,.1]
    J=np.column_stack((np.cross(x,n@T[:3,:3]),n))
    for k in range(6):
        v=np.zeros(6);v[k]=1e-6
        diff=np.einsum('ij,ij->i',n,apply(delta(T,v),x)-apply(delta(T,-v),x))/(2e-6)
        assert np.max(abs(J[:,k]-diff))<1e-7
    flat=np.zeros_like(n);flat[:,2]=1
    planar=np.column_stack((np.cross(x,flat@T[:3,:3]),flat))
    assert good(J) and not good(planar)
    return dict(jacobian_finite_difference=True,planar_rank_rejected=True)
def read_assets(root,names):
    a={n:fetch(n,root) for n in names};full=a['full'];fixed=a['fixed']
    ck(full/'map.pcd',LOCK['map_sha256']);ck(fixed/'sensor/local.txt',LOCK['local_sha256'])
    man=read(full/'manifest.json');assert man['map_sha256']==LOCK['map_sha256'] and man['source_sequence']=='construction_seq1' and not man['query_data_used_for_retention']
    tape=read(fixed/'map-replay.json');assert len(tape['maps'])==547 and tape['approval']['approved']
    assert all(j['record']['covariance_status']=='unqualified' and not j['record']['fusion_eligible'] for j in tape['maps'])
    return a,tape,Map(full/'map.pcd')
def anchor(root,out):
    a,tape,m=read_assets(root,['full','fixed','source'])
    source=a['source'];s=read(source/'source-manifest.json');assert s['source_qualification_pass'] and not s['query_reference_read'] and not s['gnss_replayed']
    ck(source/'local.txt',LOCK['local_sha256']);ck(source/'dense/packets.txt',s['packet_manifest_sha256'])
    p=[z.split() for z in (source/'dense/packets.txt').read_text().splitlines()]
    hist=read(H.parents[1]/'map/c0b3b1-startup-result.json')
    live=read(a['fixed']/'sensor/live-receipt.json');boot=live['bootstrap_source_ns']
    assert boot==p[4][1] and [z[1] for z in p[:5]]==hist['startup_stamps_ns'] and hist['seed_sha256']==tape['approval']['approved_seed_sha256']
    reg=tape['registration'];T0=pose(reg['map_odom']);Z=pose(reg['map_imu']);L=pose(p[4][2:])
    assert np.linalg.norm((T0@L-Z))<1e-7 # At bootstrap epoch, NOT delayed delivery epoch.
    assert int(boot)<int(reg['actual_available_source_ns'])<=int(reg['source_ns'])
    # Fit uses original 5 startup scans; validate 10 subsequent disjoint scans.
    def cloud(row):
        file,t,*v=row;ck(source/'dense'/file,s['cloud_sha256'][file]);return apply(pose(v),scan(source/'dense'/file))
    x=ds(np.concatenate([cloud(q) for q in p[:5]]))
    T,fit=estimate(m,x,T0)
    dt=np.linalg.norm(T[:3,3]-T0[:3,3]);dr=Rotation.from_matrix(T0[:3,:3].T@T[:3,:3]).magnitude()
    vals=[]
    for q in p[5:15]:
        x=ds(cloud(q));k,J,r=m.rows(x,T);assert good(J)
        Tv,v=estimate(m,x,T,it=6)
        v.update(scan=q[0],stamp_ns=q[1],fixed_pose_plane_rms=float(np.sqrt(np.mean(r*r))),fixed_pose_support=float(k.mean()),
                 independent_fit_delta_m=float(np.linalg.norm(Tv[:3,3]-T[:3,3])),independent_fit_delta_deg=float(np.degrees(Rotation.from_matrix(T[:3,:3].T@Tv[:3,:3]).magnitude())))
        vals.append(v)
    # Reference-free development gates, not independent absolute accuracy.
    gate=bool(fit['fraction']>=.4 and fit['plane_rms']<=.15 and dt<=.5 and dr<=math.radians(10) and
              all(v['fixed_pose_support']>=.4 and v['fixed_pose_plane_rms']<=.20 and v['independent_fit_delta_m']<=.50 and v['independent_fit_delta_deg']<=10 for v in vals))
    out=dict(stage='Map-1-C2-B1',T_map_recorded_lio=T.tolist(),historical_T_map_recorded_lio=T0.tolist(),map_sha256=LOCK['map_sha256'],source_scan_frame='imu',transform_convention='T_AB maps coordinates B to A; rotation right perturbation, translation in map',
        bootstrap_pose_stamp_ns=boot,historical_delivery_stamp_ns=reg['source_ns'],historical_epoch_closure=True,
        fit_scan_ids=[q[0] for q in p[:5]],validation_scan_ids=[q[0] for q in p[5:15]],disjoint_scan_ids=True,fit=fit,validation=vals,delta_from_historical_m=float(dt),delta_from_historical_deg=float(np.degrees(dr)),
        reference_free_geometry_gate_pass=gate,current_hf_world_binding_qualified=False,absolute_accuracy_qualified=False,production_admission=False,promotion=False,query_truth_read=False)
    return out
def cov(root,out):
    a,tape,m=read_assets(root,['full','fixed','query'])
    q=read(a['query']/'jobs.json');assert not q['query_truth_read'] and not q['precomputed_seeds_included']
    by={j['source_ns']:j for j in q['jobs']};assert len(by)==566
    records=[]
    for j in tape['maps']:
        r=j['record'];z=r['measurement'];s=by[j['source_ns']];assert s['scan_sha256']==r['source_cloud_sha256']
        p=a['query']/'scans'/s['scan'];ck(p,s['scan_sha256'])
        x=ds(scan(p));T=pose(z['position_m']+z['orientation_xyzw'])
        keep,J,r0=m.rows(x,T)
        # Whole spatial blocks assigned by deterministic parity; disjoint points.
        b=np.floor(x[keep]/1.).astype(np.int64)
        split=((b[:,0]+b[:,1]+b[:,2])%2)==0
        rec=dict(stamp_ns=j['source_ns'],scan=s['scan'],scan_sha256=s['scan_sha256'],planes=len(J),fit_planes=int(split.sum()),holdout_planes=int((~split).sum()),source_covariance_missing=True,covariance_qualified=False,fusion_eligible=False)
        if not good(J) or not good(J[split]) or not good(J[~split]):
            rec['status']='geometry_unobservable';records.append(rec);continue
        # Linearized local Gaussian model, deliberately not inferred source uncertainty.
        # H uses physical mixed tangent (right/body rot rad, map translation m).
        def calc(A,b):
            w=np.minimum(1.,.10/np.maximum(abs(b),1e-12));h=A.T@(w[:,None]*A)
            return -np.linalg.solve(h,A.T@(w*b)),h
        da,ha=calc(J[split],r0[split]);db,hb=calc(J[~split],r0[~split]);d,h=calc(J,r0)
        held=r0[~split]+J[~split]@da
        sigma=max(.02,float(np.sqrt(np.mean(held*held)))) # declared sensitivity floor, not calibration
        C=sigma*sigma*np.linalg.inv(h);C=(C+C.T)/2
        assert np.linalg.eigvalsh(C)[0]>0
        rec.update(status='conditional_geometry_model',conditional_covariance_6x6=C.tolist(),scaled_information_eigenvalues=eig(J).tolist(),
            heldout_plane_before_rms_m=float(np.sqrt(np.mean(r0[~split]**2))),heldout_plane_after_rms_m=float(np.sqrt(np.mean(held**2))),
            split_translation_disagreement_m=float(np.linalg.norm(da[3:]-db[3:])),split_rotation_disagreement_deg=float(np.degrees(np.linalg.norm(da[:3]-db[:3]))),
            split_disagreement_squared_model_units=float((da-db)@np.linalg.solve(sigma*sigma*(np.linalg.inv(ha)+np.linalg.inv(hb)),da-db)))
        records.append(rec)
    goodr=[r for r in records if r['status']=='conditional_geometry_model'];assert goodr
    write(out/'candidate-models.json',dict(tangent_order=['right_body_rx_rad','right_body_ry_rad','right_body_rz_rad','map_tx_m','map_ty_m','map_tz_m'],assumptions='local correspondences, linearized robust point-to-plane, conditional independent residual approximation, no absolute calibration',records=records,covariance_qualified=False,fusion_eligible=False))
    return dict(stage='Map-1-C2-B2',records=len(records),conditional_models=len(goodr),unobservable=len(records)-len(goodr),
        planar_heldout_before_m=stats([r['heldout_plane_before_rms_m'] for r in goodr]),planar_heldout_after_m=stats([r['heldout_plane_after_rms_m'] for r in goodr]),
        split_translation_disagreement_m=stats([r['split_translation_disagreement_m'] for r in goodr]),split_rotation_disagreement_deg=stats([r['split_rotation_disagreement_deg'] for r in goodr]),
        disagreement_squared_model_units=stats([r['split_disagreement_squared_model_units'] for r in goodr]),
        # These values are not NIS; no calibrated model of dependence or absolute truth.
        squared_disagreement_above_12_59=sum(r['split_disagreement_squared_model_units']>12.59 for r in goodr),
        covariance_qualified=False,source_approved=False,fusion_eligible=False,query_truth_read=False,promotion=False)
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='metadata':metadata(sys.argv[2].split(','),Path(sys.argv[3]))
    elif mode in ('anchor','cov'):
        root,out=map(Path,sys.argv[2:4]);out.mkdir(parents=True,exist_ok=True)
        result=(anchor if mode=='anchor' else cov)(root,out)
        result['selftest']=selftest()
        write(out/'report.json',result);print(json.dumps(result,indent=2,allow_nan=False))
        if mode=='anchor':assert result['reference_free_geometry_gate_pass'], 'independent holdout geometry gate failed'
    else:raise ValueError(mode)
