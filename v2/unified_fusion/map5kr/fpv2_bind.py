"""FPV2 map-to-LIO coordinate binding diagnostic; no official query trajectory
used. Coarse gravity/yaw + translation search on training raw scan submaps;
separate later scans use unchanged K12-MS guard and split. No production factor.
"""
import collections,json,math,sys,tempfile
from pathlib import Path
from decimal import Decimal
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.signal import fftconvolve
from scipy.ndimage import distance_transform_edt
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5h'));import seeded_match as m
CELL=1.;YAW_STEP=15;WINDOWS=(.10,.42,.73)
def lidar_track(p):
    rows=[l.split() for l in p.read_text().splitlines() if l and not l.startswith('#')]
    t=np.array([int(Decimal(r[0])*10**9) for r in rows],np.int64);v=np.array([r[1:] for r in rows],float)
    assert np.all(np.diff(t)>0) and v.shape==(len(t),7) and np.isfinite(v).all()
    v[:,3:]/=np.linalg.norm(v[:,3:],axis=1)[:,None]
    return t,v
def occupied_vertical(x):
    q=np.floor(x[:,:2]/CELL).astype(np.int64);u,ix=np.unique(q,axis=0,return_inverse=True)
    a=np.full(len(u),np.inf);b=np.full(len(u),-np.inf);np.minimum.at(a,ix,x[:,2]);np.maximum.at(b,ix,x[:,2])
    n=np.bincount(ix);return u[(b-a>=.8)&(n>=3)]
def raster(v):
    lo=v.min(axis=0);ext=v.max(axis=0)-lo+1;assert np.prod(ext)<2_000_000
    a=np.zeros(tuple(ext),np.float32);k=v-lo;a[k[:,0],k[:,1]]=1
    return a,lo
def candidates(x,map_img,map_lo):
    q=occupied_vertical(x)
    if len(q)<50:return []
    # Query vertical-cell pattern is computed only from training scans; no
    # trajectory/reference positions in retrieval or verification.
    centers=(q+.5)*CELL;out=[]
    for yaw in range(-180,180,YAW_STEP):
        R=Rotation.from_euler('z',yaw,degrees=True).as_matrix()
        xy=centers@R[:2,:2].T;v=np.unique(np.floor(xy/CELL).astype(np.int64),axis=0)
        kernel,qlo=raster(v);c=fftconvolve(map_img,kernel[::-1,::-1],mode='full')/len(v)
        # 3 distinct peaks per yaw (8m suppression), full overlap not required.
        for _ in range(3):
            loc=np.unravel_index(np.argmax(c),c.shape);score=float(c[loc])
            if score<=.10:break
            T=np.eye(4);T[:3,:3]=R;T[:2,3]=(map_lo+np.array(loc)-(np.array(kernel.shape)-1)-qlo)*CELL
            out.append((score,T));i,j=loc;c[max(i-8,0):i+9,max(j-8,0):j+9]=-1
    unique=[]
    for score,T in sorted(out,key=lambda v:-v[0]):
        if any(np.linalg.norm(T[:2,3]-B[:2,3])<5 and Rotation.from_matrix(T[:3,:3].T@B[:3,:3]).magnitude()<np.deg2rad(20) for _,B in unique):continue
        unique.append((score,T))
        if len(unique)>=10:break
    return unique
def z_candidates(x,T,xy_tree,mapxyz):
    p=m.g.apply(T,x[::max(1,len(x)//1500)])
    d,ix=xy_tree.query(p[:,:2],k=8,workers=2)
    dz=(mapxyz[ix,2]-p[:,2,None])[d<1.5]
    dz=dz[np.isfinite(dz)&(abs(dz)<80)]
    if len(dz)<50:return []
    k=np.floor(dz/.5).astype(int);u,n=np.unique(k,return_counts=True)
    out=[]
    for j in np.argsort(-n,kind='stable'):
        val=(u[j]+.5)*.5
        if all(abs(val-x)>=1.5 for x in out):out.append(float(val))
        if len(out)==2:break
    return out
def refine(x,T,tree,mapxyz):
    B=T.copy()
    for radius in (2.5,1.25,.75):
        for _ in range(6):
            p=m.g.apply(B,x);d,i=tree.query(p,workers=2);keep=d<radius
            if keep.sum()<80:return None
            a=p[keep];b=mapxyz[i[keep]];w=np.minimum(1.,.5/np.maximum(d[keep],1e-9));w/=w.sum()
            ac=w@a;bc=w@b;u,_,v=np.linalg.svd(((a-ac)*w[:,None]).T@(b-bc));D=np.eye(3);D[2,2]=np.linalg.det(v.T@u.T);R=v.T@D@u.T
            V=B.copy();V[:3,:3]=R@B[:3,:3];V[:3,3]=R@(B[:3,3]-ac)+bc
            if np.linalg.norm(V[:3,3]-T[:3,3])>8 or Rotation.from_matrix(T[:3,:3].T@V[:3,:3]).magnitude()>np.deg2rad(22):return None
            B=V
    d,_=tree.query(m.g.apply(B,x),workers=2);mask=d<.75
    if mask.sum()<80:return None
    tilt=float(np.degrees(np.arccos(np.clip(B[2,2],-1,1))))
    if tilt>10:return None
    return B,dict(training_near_fraction=float(mask.mean()),training_nn_rms_m=float(np.sqrt(np.mean(d[mask]**2))),tilt_deg=tilt)
def analyze(case,mp,qp,lio,out):
    out.mkdir(parents=True,exist_ok=True)
    R=dict(stage='locked',case=case,query_truth_read=False,reference_seed_used=False,formal_accuracy=False,source_map_coordinate_binding_certified=False,online_runtime=False,promotion=False,raw_scans_not_deskewed=True,sensor_to_recorded_lio_pose_identity_hypothesis=True)
    try:
        L=m.read(U/'map5h/ARTIFACT_LOCK.json')
        mn='map5F-FPV2-'+case+'-source-map';qn='map5G-FPV2-transition-native-query-tape'
        for n,p in ((mn,mp),(qn,qp)):m.receipt.meta(L[n]);m.receipt.tree(L[n],p)
        l=m.read(U/'map5h/LIO_LOCK.json');m.receipt.meta(l);m.receipt.tree(l,lio)
        a=m.read(mp/'report.json');b=m.read(qp/'report.json')
        assert m.read(lio/'c6-evidence/qualification.json')['source_lock']['sha256']==b['source_lock']['source']['sha256']
        fine=mp/a['map']['fine']['path'];coarse=mp/a['map']['coarse']['path']
        assert m.receipt.sha(fine)==a['map']['fine']['sha256'] and m.receipt.sha(coarse)==a['map']['coarse']['sha256']
        xyz=m.pcd(coarse);mapcells=occupied_vertical(xyz);assert len(mapcells)>100
        img,lo=raster(mapcells);img=np.exp(-.5*(distance_transform_edt(img==0)/1.)**2).astype(np.float32)
        tree=cKDTree(xyz);xy_tree=cKDTree(xyz[:,:2]);t,v=lidar_track(lio/'f2a2/C1/lio_local.tum')
        roster=m.read(qp/'query-roster.json');assert m.receipt.sha(qp/'query-roster.json')==b['roster_sha256']
        available=[]
        for i,r in enumerate(roster):
            h=r['header_ns'];j=int(np.searchsorted(t,h,side='right')-1)
            if j>=0 and h-int(t[j])<=150_000_000:available.append((i,j,r))
        assert len(available)>30
        def cloud(ent):
            i,j,r=ent;p=qp/'scans'/r['file'];assert m.receipt.sha(p)==r['pcd_sha256']
            return m.pcd(p),m.g.pose(v[j])
        results=[];bindings=[]
        with tempfile.TemporaryDirectory(prefix='fpv2-binding-') as d:
            d=Path(d);tiles=m.Tiles(fine,d)
            for f in WINDOWS:
                j=int(f*len(available));train=available[j:j+3];held=available[j+3:j+6]
                assert len(train)==len(held)==3 and train[-1][2]['header_ns']<held[0][2]['header_ns']
                origin=cloud(train[0])[1][:3,3];shift=np.eye(4);shift[:3,3]=-origin
                x=m.g.ds(np.concatenate([m.g.apply(shift@O,c) for c,O in map(cloud,train)]),.5)
                # Match only local sensor returns within a bounded 45m XY radius.
                x=x[np.linalg.norm(x[:,:2],axis=1)<=45]
                assert len(x)>100
                ix=np.linspace(0,len(x)-1,min(7000,len(x)),dtype=int);sub=x[ix];ref=[]
                for score,T in candidates(x,img,lo):
                    for z in z_candidates(sub,T,xy_tree,xyz):
                        S=T.copy();S[2,3]=z;out0=refine(sub,S,tree,xyz)
                        if out0 is not None:
                            V,r=out0;ref.append((V,dict(retrieval_score=score,**r)))
                top=[]
                for V,r in sorted(ref,key=lambda a:(-a[1]['training_near_fraction'],a[1]['training_nn_rms_m'])):
                    if any(np.linalg.norm(V[:3,3]-W[:3,3])<3 and Rotation.from_matrix(W[:3,:3].T@V[:3,:3]).magnitude()<np.deg2rad(10) for W,_ in top):continue
                    top.append((V,r))
                    if len(top)==3:break
                rr=[]
                for V,metrics in top:
                    B=V@shift;tests=[]
                    for ent in held:
                        raw,O=cloud(ent);z,_=m.trial(tiles,raw,B@O)
                        z['source_index']=ent[0];tests.append(z)
                    rr.append(dict(T_map_recorded_lio=B.tolist(),training=metrics,heldout=tests,heldout_pass=sum(z['accepted'] for z in tests),qualifies=all(z['accepted'] for z in tests)))
                good=[r for r in rr if r['qualifies']]
                if len(good)==1:bindings.append(np.array(good[0]['T_map_recorded_lio']))
                item=dict(window_fraction=f,training_indices=[z[0] for z in train],heldout_indices=[z[0] for z in held],training_points=len(x),coarse_refined_candidates=len(ref),evaluations=rr,unique_heldout_pass=len(good)==1)
                results.append(item);print('window',f,'coarse refined',len(ref),'strict heldout passes',[r['heldout_pass'] for r in rr],flush=True)
                m.write(out/'windows.json',results)
        diffs=[m.delta(a,b) for j,a in enumerate(bindings) for b in bindings[j+1:]]
        R.update(stage='completed',source_map_sha256=m.receipt.sha(fine),query_roster_sha256=m.receipt.sha(qp/'query-roster.json'),past_lio_associations=len(available),vertical_source_cells=len(mapcells),windows=len(results),window_summaries=[dict(f=x['window_fraction'],refined=x['coarse_refined_candidates'],heldout=[r['heldout_pass'] for r in x['evaluations']],unique=x['unique_heldout_pass']) for x in results],
                 unique_windows=len(bindings),cross_window_deltas=diffs,cross_window_diagnostic_pass=bool(len(bindings)>=2 and all(x['position_m']<=1 and x['rotation_deg']<=5 for x in diffs)),emitted_HF_factors=0)
    finally:
        m.write(out/'report.json',R);print(json.dumps(R,allow_nan=False),flush=True)
if __name__=='__main__':analyze(sys.argv[1],*map(Path,sys.argv[2:]))
