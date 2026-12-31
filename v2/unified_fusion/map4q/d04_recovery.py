"""Bounded, reference-free D04 recovery feasibility probe. Offline hypotheses
only; never submit a factor or alter HF anchor. Not a global-localization solver.
All search parameters fixed before this run; use real archived causal seeds,
native scans and earlier exact LIO epochs. No future scan or reference input.
"""
import collections as C,json,sys,time,itertools
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4p'))
from d04_rank import load,read,write,sha,g,GuardModels,solve_guard,split
NS=1_000_000_000
def pose(v):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(v[3:]).as_matrix();T[:3,3]=v[:3];return T
def dp(A,B):return float(np.linalg.norm(A[:3,3]-B[:3,3])),float(np.degrees(Rotation.from_matrix(A[:3,:3].T@B[:3,:3]).magnitude()))
def perturb(S,p):
    X=S.copy();X[:3,:3]=Rotation.from_euler('z',p[3],degrees=True).as_matrix()@S[:3,:3];X[:3,3]+=p[:3];return X
def grid(x,y,z,a):return np.asarray(list(itertools.product(x,y,z,a)),float)
def diverse(p,c,limit,dist,yaw):
    o=[]
    for i in np.argsort(c,kind='stable'):
        if all(np.linalg.norm(p[i,:3]-p[j,:3])>=dist or abs(p[i,3]-p[j,3])>=yaw for j in o):
            o.append(i)
            if len(o)==limit:break
    return p[o]
def cost(k,x,S,P):
    # Truncated Euclidean distance on *map-only* voxel representatives. This
    # only ranks hypotheses; never used as a confidence or factor covariance.
    result=np.empty(len(P));R=Rotation.from_euler('z',P[:,3,None],degrees=True).as_matrix()
    X=x@S[:3,:3].T
    for lo in range(0,len(P),64):
        hi=min(lo+64,len(P));z=np.einsum('nij,kj->nki',R[lo:hi],X)+S[:3,3]+P[lo:hi,None,:3]
        d,_=k.query(z.reshape(-1,3),workers=2,distance_upper_bound=2.5)
        result[lo:hi]=np.minimum(d,2.5).reshape(hi-lo,len(x)).mean(axis=1)
    return result
def search(m,tree,raw,S):
    x=g.ds(raw,1.);x=x[np.linspace(0,len(x)-1,min(192,len(x)),dtype=int)]
    # Recovery envelope chosen from earlier diagnostic scale (not independent
    # of prior development); ±32m xy, ±4m z, ±20 deg yaw only. It is not global.
    p=grid(range(-32,33,4),range(-32,33,4),(-4,0,4),(-20,-10,0,10,20))
    a=diverse(p,cost(tree,x,S,p),10,4,10)
    p=np.unique(np.concatenate([q+grid(range(-2,3),range(-2,3),(-1,0,1),(-5,0,5)) for q in a]),axis=0)
    p=p[(abs(p[:,:2])<=32).all(axis=1)&(abs(p[:,2])<=4)&(abs(p[:,3])<=20)]
    a=diverse(p,cost(tree,x,S,p),8,1.5,5)
    p=np.unique(np.concatenate([q+grid((-.75,0,.75),(-.75,0,.75),(-.5,0,.5),(-2.5,0,2.5)) for q in a]),axis=0)
    p=p[(abs(p[:,:2])<=32).all(axis=1)&(abs(p[:,2])<=4)&(abs(p[:,3])<=20)]
    p=np.unique(np.vstack((p,np.zeros((1,4)))),axis=0)
    c=cost(m.base.k,x,S,p);q=diverse(p,c,12,.6,3.)
    # Always audit unperturbed seed as a comparator, independent of score.
    if not any(np.array_equal(v,np.zeros(4)) for v in q):q=np.vstack((q,np.zeros((1,4))))
    return q,cost(m.base.k,x,S,q)
def schedule(old):
    # Fixed causal probes after the first five consecutive rejects, every 30s.
    p=[];streak=0;last=None
    for i,r in enumerate(old):
        streak=0 if r['reason']=='published' else streak+1
        if streak>=5 and (last is None or r['source_ns']-last>=30*NS):
            p.append((i,'natural_loss'));last=r['source_ns']
    # Two preregistered healthy controls, with a known applied coarse shock.
    for i in (30,80):
        assert old[i]['reason']=='published';p.append((i,'healthy_synthetic'))
    return sorted(p)
def run(native,path,prior,out,shard,shards,limit=None):
    arm,old,rr,xyz=load(native,path,prior);m=GuardModels(path);tree=cKDTree(g.ds(m.base.x,1.))
    L={r['stamp_ns']:pose(r['normalized_pose']) for r in read(arm/'lio-roster.json')}
    imu=np.array(read(arm/'bag-input.json')['/livox/imu']['header_ns'],dtype=np.int64)
    allp=schedule(old);want=allp[shard::shards];rows=[]
    for i,kind in want[:limit]:
        start=time.monotonic();a=old[i];t=a['source_ns'];S=np.asarray(a['seed_T_map_imu'])
        if kind=='healthy_synthetic':S=perturb(S,np.array([12.,-8.,0.,10.]))
        previous=[i-1,i-2];assert min(previous)>=0
        r0=rr[i];prior_ok=all(rr[j]['release_ns']<=r0['release_ns'] and rr[j]['lio_delivery_ns']<=r0['release_ns'] and 0<t-old[j]['source_ns']<=3*NS for j in previous)
        ii=np.searchsorted(imu,[old[previous[-1]]['source_ns'],t]);prior_ok=prior_ok and max(np.diff(imu[ii[0]:ii[1]+1]),default=NS)<=100_000_000
        x=xyz(a,r0);r=dict(index=i,kind=kind,source_ns=t,prior_reason=a['reason'],prior_geometric_reason=a['geometry']['reason'],previous_source_ns=[old[j]['source_ns'] for j in previous],
          prior_only_scan_validation=True,reference_absent=True,qualified=False)
        if not prior_ok:r.update(disposition='causal_window_unqualified');rows.append(r);continue
        past=[(old[j]['source_ns'],xyz(old[j],rr[j])) for j in previous]
        Q,c=search(m,tree,x,S);hits=[];diag=[]
        for p,cc in zip(Q,c):
            V=perturb(S,p);T,reason=solve_guard(m,x,V);z=dict(offset=p.tolist(),coarse_cost_m=float(cc),geometry_reason=reason['reason'],validated=False)
            if T is not None:
                s=split(m.model,x,V);z['split_pass']=bool(s['passed'])
                if s['passed']:
                    chk=[]
                    for tj,raw in past:
                        P=T@np.linalg.inv(L[t])@L[tj];A,b=solve_guard(m,raw,P)
                        d=dp(P,A) if A is not None else None
                        chk.append(dict(source_ns=tj,reason=b['reason'],correction_m=d[0] if d else None,correction_deg=d[1] if d else None,passed=bool(d is not None and d[0]<=.25 and d[1]<=3)))
                    z['heldout']=chk;z['validated']=all(v['passed'] for v in chk)
                    if z['validated']:hits.append((T,float(cc)))
            diag.append(z)
        clusters=[]
        for T,c0 in sorted(hits,key=lambda v:v[1]):
            if all(dp(T,A)[0]>.5 or dp(T,A)[1]>5 for A,c1 in clusters):clusters.append((T,c0))
        r.update(hypotheses=diag,validated_hypotheses=len(hits),distinct_validated_clusters=len(clusters),
           qualified=len(clusters)==1,disposition='unique_shadow_hypothesis' if len(clusters)==1 else ('ambiguous' if len(clusters)>1 else 'no_validated_hypothesis'),
           compute_s=time.monotonic()-start)
        if r['qualified']:
            T=clusters[0][0];r['shadow_T_map_imu']=T.tolist();d=dp(S,T);r.update(correction_m=d[0],correction_deg=d[1])
            if kind=='healthy_synthetic':
                d=dp(np.asarray(a['T_map_imu']),T);r.update(delta_to_historical_map_pose_m=d[0],delta_to_historical_map_pose_deg=d[1])
        rows.append(r);print({k:v for k,v in r.items() if k not in ('hypotheses','shadow_T_map_imu')},flush=True)
    out.mkdir(parents=True,exist_ok=True);write(out/'rows.json',rows)
    rep=dict(stage='Map-4Q-D04-bounded-recovery-shadow',shard=shard,shards=shards,full_probe_roster=[dict(index=i,kind=k,source_ns=old[i]['source_ns']) for i,k in allp],
      count=len(rows),dispositions=dict(C.Counter(r['disposition'] for r in rows)),qualified=sum(r['qualified'] for r in rows),
      bounded_xy_m=32,bounded_z_m=4,bounded_yaw_deg=20,reference_absent=True,future_scans_absent=True,shadow_pose_output_only=True,
      runtime_admission=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',rep);print(rep)
if __name__=='__main__':
    native,path,prior,out,shard,shards,*lim=sys.argv[1:]
    run(*map(Path,(native,path,prior,out)),int(shard),int(shards),int(lim[0]) if lim else None)
