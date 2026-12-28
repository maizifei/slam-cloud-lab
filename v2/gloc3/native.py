"""Native adapters on the gravity-assisted G1 track. No query reference, position, yaw or witness consumed.
"""
import sys,time,json,subprocess,resource,importlib,hashlib,tempfile,traceback
from pathlib import Path as P
import numpy as np
from geometry import dump,voxel,sha,rigid
from refine import Refiner
method,inp,out,src=sys.argv[1:5];inp,out,src=map(P,(inp,out,src));out.mkdir(parents=True,exist_ok=True)
meta=json.loads((inp/'manifest.json').read_text())
m=np.load(inp/'map.npy',allow_pickle=False)
assert sha(inp/'map.npy')==meta['map_sha256']
qids=[q['id'] for q in meta['queries']];qm={q['id']:q for q in meta['queries']}
anchors=meta['anchors']; a={x['id']:np.load(inp/'anchors'/f'a{x["id"]:03d}.npy',allow_pickle=False) for x in anchors}
centers={x['id']:np.asarray(x['center']) for x in anchors}
def pose_world(T,i):
    T=np.array(T,dtype=float,copy=True);T[:3,3]+=centers[i]
    return T
def proposal(i,score,accepted=False,T=None,**kwargs):
    x={'anchor_id':i,'retrieval_score':float(score) if score is not None and np.isfinite(score) else None,'native_accepted':bool(accepted),**kwargs}
    if T is not None and rigid(T):x['T_map_query']=np.array(T).tolist()
    elif T is not None:x['native_accepted']=False;x['reason']='invalid_pose'
    return x
def write(rows,setup):
    dump(out/'predictions.json',{'scope':'G1_causal_gravity_no_position_yaw_or_query_reference','dataset':meta['mode'],'method':method,'input_manifest_sha256':sha(inp/'manifest.json'),'map_sha256':meta['map_sha256'],'query_ids':qids,'index':setup,'rows':rows,'max_rss_kib_parent':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,'max_rss_kib_children':resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss})
    print('GLOC_PROGRESS',method,len(rows),len(qids),rows[-1]['status'] if rows else 'setup',flush=True)
work=tempfile.TemporaryDirectory();w=P(work.name)
start=time.perf_counter();setup={'anchor_count':len(a),'actual_anchor_count':len(a),'index_description':meta['index_description'],'map_full_points':len(m),'scope':'bounded_functional_diagnostic','two_threads':True}
if method=='bbs':
    np.savetxt(w/'map.xyz',voxel(m,1.),fmt='%.5f')
    setup.update(index_rebuilt_per_query=True,map_search_points=len(voxel(m,1.)),yaw='full',roll_pitch_deg=[0,0],information='measured_gravity_fixed_coarse_4DOF')
    def run(q):
        p=w/'q.xyz';x=voxel(q,.6,3500);np.savetxt(p,x,fmt='%.5f')
        if len(x)<20:return {'status':'insufficient_points','candidates':[]}
        try:o=subprocess.check_output([str(src),str(w/'map.xyz'),str(p)],text=True,stderr=subprocess.STDOUT,timeout=30)
        except subprocess.TimeoutExpired:return {'status':'process_timeout','candidates':[]}
        r=next(json.loads(s[10:]) for s in o.splitlines() if s.startswith('GLOC_JSON '))
        T=np.asarray(r['pose']).reshape(4,4) if r['localized'] else None
        return {'status':'pose' if r['localized'] else ('native_timeout' if r['timed_out'] else 'native_reject'),'index_seconds':r['index_seconds'],'native_search_ms':r['search_ms'],'solver_points':len(x),'candidates':[proposal(None,r['score'],r['localized'],T,dof='4DOF_gravity_fixed',timed_out=r['timed_out'])]}
elif method=='sc-kiss':
    import kiss_matcher as km
    for i,x in a.items():np.savetxt(w/f'a{i:03d}.xyz',x,fmt='%.5f')
    ids=list(a);paths=[str(w/f'a{i:03d}.xyz') for i in ids]
    setup.update(index_rebuilt_per_query=True,score_direction='lower_better',information='raw_sensor_axes_upright_biased_SC')
    def run(q):
        x=voxel(q,.35,12000);p=w/'q.xyz';np.savetxt(p,x,fmt='%.5f')
        if len(x)<20:return {'status':'insufficient_points','candidates':[]}
        t=time.perf_counter()
        o=subprocess.check_output([str(src),str(p),*paths],text=True,stderr=subprocess.STDOUT,timeout=90)
        rank=[(ids[int(z.split()[1])],float(z.split()[2]),int(z.split()[3])) for z in o.splitlines() if z.startswith('GLOC_RANK ')]
        rt=time.perf_counter()-t;cs=[]
        for i,score,shift in rank[:5]:
            t=time.perf_counter()
            try:
                k=km.KISSMatcher(km.KISSMatcherConfig(.3));v=k.estimate(x,a[i]);T=np.eye(4);T[:3,:3]=v.rotation;T[:3,3]=v.translation
                n=int(k.get_num_final_inliers());nr=int(k.get_num_rotation_inliers())
                cs.append(proposal(i,score,n>=5,pose_world(T,i),dof='SE3',shift=shift,final_inliers=n,rotation_inliers=nr,verify_seconds=time.perf_counter()-t))
            except Exception as e:cs.append(proposal(i,score,False,reason=repr(e)[:400],verify_seconds=time.perf_counter()-t))
        return {'status':'pose' if any(c['native_accepted'] for c in cs) else 'native_reject','retrieval_seconds_including_index':rt,'ranked_count':len(rank),'retrieval_rank':[int(i) for i,_,_ in rank[:10]],'solver_points':len(x),'candidates':cs}
elif method=='inlier':
    from inlier import InLiER,InLiER_Matcher,InLiER_Config,VerifyConfig
    backend=importlib.import_module('inlier.core.InLiER')._BACKEND;assert str(backend).lower()=='cpp'
    enc=InLiER(InLiER_Config());mat=InLiER_Matcher(verify_config=VerifyConfig());db={};bad=[]
    for i,x in a.items():
        try:
            k,tok=enc.encode(x,verbose=False);mat.add(i,tok);db[i]=(k,tok)
        except Exception as e:bad.append({'anchor_id':i,'error':repr(e)[:300]})
    assert db;mat.finalize();setup.update(actual_anchor_count=len(db),invalid_anchors=bad,backend=str(backend),information='raw_sensor_axes_internal_ground_encoding')
    def run(q):
        x=voxel(q,.35,12000)
        if len(x)<20:return {'status':'insufficient_points','candidates':[]}
        t=time.perf_counter();k,tok=enc.encode(x,verbose=False);s1=mat.shortlist(tok,topk=min(20,len(db)))
        if not len(s1.ids):return {'status':'native_reject','retrieval_rank':[],'candidates':[]}
        s2=mat.beam_score(tok,s1.ids,topk=min(10,len(s1.ids)));rt=time.perf_counter()-t
        cs=[]
        for i,shift in zip(s2.ids[:5],s2.best_shifts[:5]):
            i=int(i);t=time.perf_counter();v=mat.verify(tok,k,db[i][1],db[i][0],azimuth_shift=shift);ok=bool(v.success)
            cs.append(proposal(i,None,ok,pose_world(v.T_sensor,i) if ok else None,dof='SE3',yaw_shift=int(shift),verify_seconds=time.perf_counter()-t,reason=None if ok else 'native_Verify_reject'))
        return {'status':'pose' if any(c['native_accepted'] for c in cs) else 'native_reject','retrieval_seconds':rt,'shortlist':[int(i) for i in s1.ids],'retrieval_rank':[int(i) for i in s2.ids[:10]],'solver_points':len(x),'candidates':cs}
elif method=='bev':
    import torch
    sys.path.insert(0,str(src));from REIN import REIN
    from RANSAC import rigidRansac
    torch.set_num_threads(2);torch.manual_seed(42);np.random.seed(42)
    ck=src/'runs/Aug08_10-17-29/model_best.pth.tar';cksha=sha(ck)
    assert cksha=='37612e1957e443beacc6024e646e0a41db9695c37ac0ee9485ddbf82cce72507'
    mod=REIN();safe=[np.core.multiarray.scalar,np.dtype,np.dtypes.Float64DType,np.dtypes.Float32DType,np.dtypes.Int64DType,np.dtypes.Int32DType]
    with torch.serialization.safe_globals(safe): cp=torch.load(ck,map_location='cpu',weights_only=True)
    mod.load_state_dict(cp['state_dict'],strict=True);mod.eval()
    def raster(x):
        x=x[(np.abs(x)<40).all(axis=1)];vox=np.unique(np.floor(x/.4).astype(int),axis=0)
        im=np.zeros((201,201),np.float32);np.add.at(im,(100-vox[:,0],100-vox[:,1]),1);im=np.minimum(im,10)
        if im.max()>0:im/=im.max()
        return torch.from_numpy(im).unsqueeze(0).repeat(3,1,1),im
    def features(im,local):
        pix=np.argwhere(im>0)[::3]
        if len(pix)>1800:pix=pix[np.linspace(0,len(pix)-1,1800,dtype=int)]
        return pix,local.permute(1,2,0)[pix[:,0],pix[:,1]].contiguous()
    ds=[];ids=list(a);images={i:raster(a[i]) for i in ids}
    with torch.inference_mode():
        for j in range(0,len(ids),2):
            _,_,g=mod(torch.stack([images[i][0] for i in ids[j:j+2]]))
            assert torch.isfinite(g).all();ds.append(g)
    D=torch.cat(ds);setup.update(checkpoint_sha256=cksha,checkpoint_epoch=int(cp.get('epoch',-1)),information='raw_sensor_axes_planar_upright_biased_model',score_direction='higher_better')
    def run(q):
        qi,im=raster(q)
        if np.count_nonzero(im)<10:return {'status':'insufficient_points','candidates':[]}
        t=time.perf_counter()
        with torch.inference_mode(): _,L,g=mod(qi.unsqueeze(0))
        sims=D@g[0];rank=sims.argsort(descending=True)[:10].tolist();rt=time.perf_counter()-t
        pq,fq=features(im,L[0]);cs=[]
        for j in rank[:5]:
            i=ids[j];t=time.perf_counter();score=float(sims[j])
            with torch.inference_mode():_,dl,_=mod(images[i][0].unsqueeze(0))
            pd,fd=features(images[i][1],dl[0]);n=0;T=None;nm=0
            if len(pq)>=3 and len(pd)>=3:
                s=fq@fd.T;nn=s.argmax(1);ii=torch.arange(len(nn));keep=(s.argmax(0)[nn]==ii).numpy();nm=int(keep.sum())
                if nm>=3:
                    try:
                        A,mask,n=rigidRansac(pq[keep].astype(float)*.4,pd[nn.numpy()[keep]].astype(float)*.4)
                        if np.isfinite(A).all():
                            C=np.array([[0.,-1.,40.],[-1.,0.,40.],[0.,0.,1.]])
                            W=C@np.vstack([A,[0,0,1]])@np.linalg.inv(C);T=np.eye(4);T[:2,:2]=W[:2,:2];T[:2,3]=W[:2,2];T=pose_world(T,i)
                    except Exception as e:print('BEV RANSAC reject',repr(e),flush=True)
            cs.append(proposal(i,score,T is not None and n>=3,T,dof='SE2_plus_anchor_z_hypothesis',mutual_matches=nm,ransac_inliers=int(n),verify_seconds=time.perf_counter()-t))
        return {'status':'pose' if any(c['native_accepted'] for c in cs) else 'native_reject','retrieval_seconds':rt,'retrieval_rank':[int(ids[j]) for j in rank],'candidates':cs}
else:raise ValueError(method)
refiner=Refiner(m);setup['preprocessing_seconds']=time.perf_counter()-start
rows=[];write(rows,setup)
for id in qids:
    q=np.load(inp/(id+'.npy'),allow_pickle=False);t=time.perf_counter()
    try:
        assert sha(inp/(id+'.npy'))==qm[id]['solver_sha256']
        g=qm[id]['gravity']
        if not g['valid']:
            r={'status':'gravity_unavailable','reason':g['reason'],'candidates':[]}
        else:
            r=run(q)
            R=np.asarray(g['T_level_query'])
            for c in r['candidates']:
                if 'T_map_query' not in c:continue
                T=np.asarray(c['T_map_query']);c['T_map_query']=(T@R).tolist()
                if c.get('native_accepted'):
                    ref=refiner.refine(q,T)
                    if 'T_map_level' in ref:ref['T_map_query']=(np.asarray(ref.pop('T_map_level'))@R).tolist()
                    c['common_refinement']=ref
            eligible=[c for c in r['candidates'] if c.get('common_refinement',{}).get('geometry_gate',False)]
            eligible.sort(key=lambda c:c['common_refinement']['support_0.5m'],reverse=True)
            ranked=[]
            for c in eligible:
                T=np.asarray(c['common_refinement']['T_map_query'])
                def distinct(z):
                    Z=np.asarray(z['common_refinement']['T_map_query']);ang=np.degrees(np.arccos(np.clip((np.trace(T[:3,:3].T@Z[:3,:3])-1)/2,-1,1)))
                    return np.linalg.norm(T[:3,3]-Z[:3,3])>=2. or ang>=20.
                if all(distinct(z) for z in ranked):
                    ranked.append(c)
            r['common_gate_status']='reject'
            r['common_selected_candidate']=None
            if ranked:
                if len(ranked)>1 and ranked[0]['common_refinement']['support_0.5m']-ranked[1]['common_refinement']['support_0.5m']<.05:
                    r['common_gate_status']='ambiguous_spatially_distinct'
                else:
                    r['common_gate_status']='pose_candidate';r['common_selected_candidate']=r['candidates'].index(ranked[0])
    except subprocess.TimeoutExpired:r={'status':'process_timeout','candidates':[]}
    except Exception as e:
        traceback.print_exc();r={'status':'adapter_error','error':repr(e)[:800],'candidates':[]}
    r.update(query_id=id,total_wrapper_seconds=time.perf_counter()-t,raw_solver_points=len(q))
    rows.append(r);write(rows,setup)
# Explicit algorithm negatives are valid observations; infrastructure/adapter failures are not.
sys.exit(2 if any(r['status']=='adapter_error' for r in rows) else 0)
