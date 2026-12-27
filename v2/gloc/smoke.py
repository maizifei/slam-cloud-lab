"""Native integration smoke. Synthetic truth used only in evaluation."""
import json,pathlib,sys,time,subprocess,hashlib,importlib,resource
import numpy as np
P=pathlib.Path
method,output,src=sys.argv[1:4];out=P(output);out.mkdir(parents=True,exist_ok=True)
rng=np.random.default_rng(42)
def scene(seed):
    r=np.random.default_rng(seed)
    floor=np.c_[r.uniform(-24,24,(5000,2)),r.normal(-1.7,0.025,5000)]
    parts=[floor]
    for i in range(28):
        ctr=r.uniform(-24,24,2); h=r.uniform(1.4,7.0)
        x=r.normal(ctr[0],r.uniform(.15,1.5),300)
        y=r.normal(ctr[1],r.uniform(.15,1.5),300)
        z=r.uniform(-1.7,h-1.7,300)
        parts.append(np.c_[x,y,z])
    return np.vstack(parts).astype('float32')
a=scene(42); b=[scene(43),a,scene(44)]
theta=np.pi/3
R=np.array([[np.cos(theta),-np.sin(theta),0],[np.sin(theta),np.cos(theta),0],[0,0,1]],dtype='float32')
t=np.array([1.2,-.8,0.],dtype='float32')
q=(a-t)@R
def errs(T):
    T=np.asarray(T);assert T.shape==(4,4) and np.isfinite(T).all()
    return {'translation_error_m':float(np.linalg.norm(T[:3,3]-t)),'rotation_error_deg':float(np.degrees(np.arccos(np.clip((np.trace(R.T@T[:3,:3])-1)/2,-1,1)))),'T_db_query':T.tolist()}
def write(r):
    r.update({'method':method,'scope':'synthetic_native_smoke_not_paper_benchmark','expected_db':1,'max_rss_kib':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss})
    (out/'smoke.json').write_text(json.dumps(r,indent=2,allow_nan=False))
    print(json.dumps(r,indent=2,allow_nan=False),flush=True)
start=time.perf_counter()
if method=='inlier':
    from inlier import InLiER,InLiER_Matcher,InLiER_Config,VerifyConfig
    backend=importlib.import_module('inlier.core.InLiER')._BACKEND
    assert str(backend).lower()=='cpp',backend
    enc=InLiER(InLiER_Config()); mat=InLiER_Matcher(verify_config=VerifyConfig())
    d=[enc.encode(x,verbose=False) for x in b]
    for i,(_,tok) in enumerate(d):mat.add(i,tok)
    mat.finalize(); k,tok=enc.encode(q,verbose=False)
    s1=mat.shortlist(tok,topk=3);s2=mat.beam_score(tok,s1.ids,topk=3)
    ids=[int(i) for i in s2.ids]; r={'backend':str(backend),'shortlist':[int(i) for i in s1.ids],'ranking':ids,'verified':False}
    if ids:
        best=ids[0];v=mat.verify(tok,k,d[best][1],d[best][0],azimuth_shift=s2.best_shifts[0]);r['verified']=bool(v.success)
        if v.success:r.update(errs(v.T_sensor))
    r['synthetic_gate']=r['verified'] and ids[0]==1 and r['translation_error_m']<1.0 and r['rotation_error_deg']<10
    # Separate diagnostic: pure yaw, no translation; original translation challenge remains unchanged.
    kc,tc=enc.encode(a@R,verbose=False)
    c1=mat.shortlist(tc,topk=3);c2=mat.beam_score(tc,c1.ids,topk=3)
    cx=[int(i) for i in c2.ids];control={'ranking':cx,'verified':False,'query':'pure_yaw_same_origin'}
    if cx:
        cv=mat.verify(tc,kc,d[cx[0]][1],d[cx[0]][0],azimuth_shift=c2.best_shifts[0])
        control['verified']=bool(cv.success)
        if cv.success:
            CT=np.asarray(cv.T_sensor); control.update({'T_db_query':CT.tolist(),'translation_error_m':float(np.linalg.norm(CT[:3,3])),'rotation_error_deg':float(np.degrees(np.arccos(np.clip((np.trace(R.T@CT[:3,:3])-1)/2,-1,1))))})
    r['positive_control']=control

elif method=='sc-kiss':
    import kiss_matcher as km
    paths=[out/f'input-{i}.xyz' for i in range(4)]
    for p,x in zip(paths,[q,*b]):np.savetxt(p,x,fmt='%.6f')
    try:
        o=subprocess.check_output([src,*map(str,paths)],text=True)
    finally:
        for p in paths:p.unlink()
    ranked=[(int(l.split()[1]),float(l.split()[2]),int(l.split()[3])) for l in o.splitlines() if l.startswith('GLOC_RANK ')]
    assert ranked
    best=ranked[0][0];matcher=km.KISSMatcher(km.KISSMatcherConfig(.3));v=matcher.estimate(q,b[best])
    T=np.eye(4);T[:3,:3]=v.rotation;T[:3,3]=v.translation
    r={'ranked':ranked,'rotation_inliers':int(matcher.get_num_rotation_inliers()),'final_inliers':int(matcher.get_num_final_inliers()),**errs(T)}
    r['synthetic_gate']=best==1 and r['final_inliers']>=5 and r['translation_error_m']<1 and r['rotation_error_deg']<10
elif method=='bev':
    import torch
    sys.path.insert(0,src)
    from REIN import REIN
    from RANSAC import rigidRansac
    torch.set_num_threads(2);torch.manual_seed(42);np.random.seed(42)
    ck=P(src)/'runs/Aug08_10-17-29/model_best.pth.tar'
    with ck.open('rb') as f:sha=hashlib.file_digest(f,'sha256').hexdigest()
    (out/'checkpoint-identity.json').write_text(json.dumps({'path':str(ck.relative_to(src)),'sha256':sha,'bytes':ck.stat().st_size},indent=2))
    model=REIN()
    # Author checkpoint includes a numpy scalar in metadata. Permit only numeric constructors.
    safe=[np.core.multiarray.scalar,np.dtype,np.dtypes.Float64DType,np.dtypes.Float32DType,np.dtypes.Int64DType,np.dtypes.Int32DType]
    with torch.serialization.safe_globals(safe):
        checkpoint=torch.load(ck,map_location='cpu',weights_only=True)
    model.load_state_dict(checkpoint['state_dict'],strict=True);model.eval()
    # Upstream 0.4m / 80m BEV convention. Numpy voxel reduction avoids Open3D dependency.
    def bev(x):
        x=x[(np.abs(x)<40).all(axis=1)]
        vox=np.unique(np.floor(x/.4).astype(int),axis=0)
        img=np.zeros((201,201),dtype='float32');np.add.at(img,(100-vox[:,0],100-vox[:,1]),1)
        img=np.minimum(img,10);img=img/img.max()
        return torch.from_numpy(img).unsqueeze(0).repeat(3,1,1),img
    data=[bev(x) for x in [q,*b]]
    with torch.inference_mode(): _,local,g=model(torch.stack([x[0] for x in data]))
    assert torch.isfinite(g).all() and torch.isfinite(local).all()
    rank=(g[1:]@g[0]).argsort(descending=True).tolist();best=rank[0]
    # Native local descriptor + mutual NN and author RANSAC, no pose prior.
    def feats(i):
        pix=np.argwhere(data[i][1]>0)[::3]
        return pix,local[i].permute(1,2,0)[pix[:,0],pix[:,1]].contiguous()
    pq,fq=feats(0);pd,fd=feats(best+1)
    sims=fq@fd.T;j=sims.argmax(1);ii=torch.arange(len(j));keep=(sims.argmax(0)[j]==ii).numpy()
    # RANSAC internally swaps row/col to x/y; upstream BEV x-axis points along negative row.
    r={'checkpoint_sha256':sha,'checkpoint_epoch':int(checkpoint.get('epoch',-1)),'global_desc_shape':list(g.shape),'local_desc_shape':list(local.shape),'ranking':rank,'mutual_matches':int(keep.sum()),'planar_pose_only':True,'author_checkpoint_strict_load':True}
    if keep.sum()>=3:
        A,mask,n=rigidRansac(pq[keep].astype(float)*.4,pd[j.numpy()[keep]].astype(float)*.4)
        if np.isfinite(A).all():
            # pixel (col,row) => metres in (x,y) via axis inversion/swap and image-center shift
            C=np.array([[0.,-1.,40.],[-1.,0.,40.],[0.,0.,1.]])
            A3=np.vstack([A,[0,0,1]])
            W=C@A3@np.linalg.inv(C)
            T=np.eye(4);T[:2,:2]=W[:2,:2];T[:2,3]=W[:2,2]
            r.update(errs(T));r['ransac_inliers']=int(n)
    # Functional pass is checkpoint + finite descriptors, accuracy gate is separate.
    r['synthetic_gate']=best==1 and r.get('ransac_inliers',0)>=3 and r.get('translation_error_m',999)<2 and r.get('rotation_error_deg',999)<15
else:raise ValueError(method)
r['wall_seconds']=time.perf_counter()-start
write(r)
# Do not conflate a rejected synthetic pose with missing environment; fail pose gate explicitly.
sys.exit(0 if r['synthetic_gate'] else 2)
