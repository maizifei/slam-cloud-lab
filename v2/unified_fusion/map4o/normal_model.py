"""Map-only physical-neighborhood normal candidates; frozen guard is primary.

Same correspondence vertices, NN radius, normal validity thresholds and
solver. Fill only normals invalid in the original K12-MS model. Require two
nested physical-radius PCA fits to agree. Full radius membership is required;
when the capped query overflows, conservatively reject this neighborhood.
"""
import collections as C,hashlib,json,sys,time
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map2e'))
from guard import GuardModels,solve_guard
from candidate import g,estimate,split,delta
R=(.30,.45,.60)
PAIRS={'r30_45':(0,1),'r45_60':(1,2)}
MIN_NEIGHBORS=12
CAP=128
COS=np.cos(np.deg2rad(15.))
MAX_CENTER_PLANE_DELTA=.05
def read(p):return json.loads(p.read_text())
def write(p,z):p.write_text(json.dumps(z,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def mask_sha(x):return hashlib.sha256(np.packbits(x).tobytes()).hexdigest()
def quant(a):return [float(x) for x in np.percentile(a,[5,50,95])] if len(a) else None
def fits(m,idx):
    # Fit from all v10 (or existing fixed source-map) points in physical
    # balls, not only the invalid points. Memory bounded by chunk and CAP.
    d,j=m.k.query(m.x[idx],k=CAP+1,workers=2,distance_upper_bound=R[-1])
    q=m.x[np.minimum(j[:,:CAP],len(m.x)-1)]-m.x[idx,None,:]
    result=[]
    for rad in R:
        keep=d[:,:CAP]<rad;count=keep.sum(axis=1);overflow=d[:,CAP]<rad
        enough=(count>=MIN_NEIGHBORS)&~overflow
        center=np.zeros((len(idx),3));normal=np.zeros_like(center);valid=np.zeros(len(idx),bool)
        n0=np.flatnonzero(enough);v=np.empty((0,3))
        if len(n0):
            x=q[n0];w=keep[n0];n=count[n0];c=np.einsum('nki,nk->ni',x,w)/n[:,None]
            x=x-c[:,None,:];x*=w[:,:,None]
            v,u=np.linalg.eigh(np.einsum('nki,nkj->nij',x,x)/n[:,None,None])
            ok=(v[:,1]>1e-6)&(v[:,0]<.15*v[:,1])
            center[n0]=c+m.x[idx[n0]];normal[n0]=u[:,:,0];valid[n0]=ok
        st=dict(eligible=int(valid.sum()),too_few=int((count<MIN_NEIGHBORS).sum()),overflow=int(overflow.sum()),
                enough=int(enough.sum()),variance_reject=int((v[:,1]<=1e-6).sum()),
                eigenratio_reject=int(((v[:,1]>1e-6)&~(v[:,0]<.15*v[:,1])).sum()))
        result.append((center,normal,valid,st))
    return result
def build(path,out):
    out.mkdir(parents=True,exist_ok=True);start=time.monotonic();m=GuardModels(path);base=m.model;idx=np.flatnonzero(~base.ok)
    stores={k:[[],[],[]] for k in PAIRS};counts={str(r):C.Counter() for r in R};paircounts={k:C.Counter() for k in PAIRS}
    for lo in range(0,len(idx),4096):
        ids=idx[lo:lo+4096];ff=fits(base,ids)
        for r,z in zip(R,ff):counts[str(r)].update(z[3])
        for name,(i,j) in PAIRS.items():
            ci,ni,vi,_=ff[i];cj,nj,vj,_=ff[j];both=vi&vj
            cos=np.abs(np.einsum('ij,ij->i',ni,nj));plane=np.abs(np.einsum('ij,ij->i',cj-ci,nj))
            ok=both&(cos>=COS)&(plane<=MAX_CENTER_PLANE_DELTA)
            paircounts[name].update(dict(both_valid=int(both.sum()),normal_disagree=int((both&(cos<COS)).sum()),
                center_plane_disagree=int((both&(cos>=COS)&(plane>MAX_CENTER_PLANE_DELTA)).sum()),added=int(ok.sum())))
            for a,b in zip(stores[name],(ids[ok],cj[ok],nj[ok])):a.append(b)
    V={}
    for name,(ii,cc,nn) in stores.items():
        i=np.concatenate(ii) if ii else np.empty(0,np.int64);c=np.concatenate(cc) if cc else np.empty((0,3));n=np.concatenate(nn) if nn else np.empty((0,3))
        assert len(i)==len(c)==len(n)==paircounts[name]['added'] and np.all(np.diff(i)>0) and not base.ok[i].any()
        assert np.isfinite(c).all() and np.isfinite(n).all() and (len(n)==0 or np.max(abs(np.linalg.norm(n,axis=1)-1))<1e-10)
        fp=out/(name+'.npz');np.savez_compressed(fp,index=i,center=c,normal=n)
        V[name]=dict(**paircounts[name],new_valid=int(base.ok.sum())+len(i),file=fp.name,sha256=sha(fp))
    r=dict(stage='Map-4O-physical-radius-model',map_sha256=sha(path),points=len(base.x),baseline_model=m.stats(),baseline_mask_sha256=mask_sha(base.ok),
        original_invalid=len(idx),radii_m=list(R),min_neighbors=MIN_NEIGHBORS,cap=CAP,overflow_reject=True,
        original_normal_thresholds=dict(max_radius_m=.65,lambda1_min=1e-6,lambda0_over_lambda1_max=.15),
        cross_radius_max_angle_deg=15,cross_radius_max_center_plane_delta_m=MAX_CENTER_PLANE_DELTA,counts={k:dict(v) for k,v in counts.items()},
        candidates=V,build_s=time.monotonic()-start,same_correspondence_vertices=True,existing_normals_preserved=True,map_only=True,
        no_query_reference=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',r);print(json.dumps(r,indent=2));return r
class Extended(g.Map):
    def __init__(self,base,i,c,n,name):
        self.x=base.x;self.k=base.k;self.ok=base.ok.copy();self.center=base.center.copy();self.n=base.n.copy()
        assert not self.ok[i].any();self.ok[i]=True;self.center[i]=c;self.n[i]=n
        self.map_stats=dict(policy=name,points=len(self.x),base_valid=int(base.ok.sum()),added=len(i),valid=int(self.ok.sum()))
def load(path,root):
    r=read(root/'report.json');assert r['map_sha256']==sha(path) and r['stage']=='Map-4O-physical-radius-model' and r['map_only']
    assert r['radii_m']==list(R) and r['min_neighbors']==MIN_NEIGHBORS and r['cap']==CAP
    m=GuardModels(path);base=m.model;assert r['points']==len(base.x) and r['baseline_model']==m.stats() and r['baseline_mask_sha256']==mask_sha(base.ok)
    V={}
    for name,z in r['candidates'].items():
        f=root/z['file'];assert name in PAIRS and sha(f)==z['sha256']
        with np.load(f,allow_pickle=False) as a:i,c,n=a['index'],a['center'],a['normal']
        assert len(i)==len(c)==len(n)==z['added'] and np.all(np.diff(i)>0) and np.all((i>=0)&(i<len(base.x))) and not base.ok[i].any()
        assert np.isfinite(c).all() and np.isfinite(n).all() and (len(n)==0 or np.max(abs(np.linalg.norm(n,axis=1)-1))<1e-10)
        V[name]=Extended(base,i,c,n,name);assert V[name].map_stats['valid']==z['new_valid']
    assert set(V)==set(PAIRS)
    return m,V
def solve_extra(model,raw,seed,original):
    T,s=original
    # Neither replace an existing accepted pose nor bypass any non-support reject.
    if T is not None or s['reason']!='support':return T,dict(s,extra_attempted=False)
    assert s['primary_reason']=='support'
    V,b=estimate(model,raw,seed);a=dict(extra_attempted=True,baseline_reason='support',fallback_model=model.map_stats['policy'])
    if V is None:return None,dict(b,**a)
    c=split(model,raw,seed)
    if not c['passed']:return None,{**b,**a,'reason':'radius_split_reject','split':c}
    return V,dict(b,**a,split=c)
def scale_report(paths,out):
    from scipy.spatial import cKDTree
    report={}
    for name,path in paths.items():
        x=g.scan(path);k=cKDTree(x);ids=np.linspace(0,len(x)-1,min(50000,len(x)),dtype=np.int64);d,i=k.query(x[ids],k=12,workers=2)
        stats={}
        for K in (6,12):
            q=x[i[:,:K]];q-=q.mean(axis=1)[:,None,:];v=np.linalg.eigvalsh(np.einsum('nki,nkj->nij',q,q)/K)
            r=d[:,K-1];eligible=(r<.65)&(v[:,1]>1e-6)&(v[:,0]<.15*v[:,1]);vr=v[:,0]/np.maximum(v[:,1],1e-20)
            stats[str(K)]=dict(radius_p05_p50_p95_m=quant(r),eig_ratio_p05_p50_p95=quant(vr),eligible_fraction=float(eligible.mean()),
               radius_reject=int((r>=.65).sum()),variance_reject=int(((r<.65)&(v[:,1]<=1e-6)).sum()),planarity_reject=int(((r<.65)&(v[:,1]>1e-6)&(v[:,0]>=.15*v[:,1])).sum()))
        report[name]=dict(points=len(x),sample=len(ids),map_sha256=sha(path),fixed_K=stats)
    out.mkdir(parents=True,exist_ok=True);r=dict(stage='Map-4O-map-only-neighborhood-scale',maps=report,query_data_absent=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',r);print(json.dumps(r,indent=2))
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='build':build(*map(Path,a))
    elif mode=='scale':scale_report(dict(zip(('v10','v05','raw'),map(Path,a[:3]))),Path(a[3]))
