"""D03 evaluator-only GT-interpolated dewarp and local geometric ambiguity study."""
import csv,json,sqlite3,sys
from pathlib import Path
from collections import defaultdict
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation,Slerp
from e06_b2e5b_runtime import verify_runtime,sha
from e06_b2e3b_map import read_pcd
from e06_b2e5f1_diagnose import load
from e06_b2e5f2_geometry import xyz
# Fixed finite perturbations about reference pose, NOT localization inputs.
OFFSETS=[(x,0.,0.) for x in (-1.,-.5,.5,1.)]+[(0.,y,0.) for y in (-1.,-.5,.5,1.)]+[(0.,0.,a) for a in (-20.,-10.,10.,20.)]
def support(tree,points,p,q):
    d=tree.query(q.apply(points)+p,k=1,workers=1)[0]
    return float(np.mean(d<=.5))
def main(ds,rt,ev,run,score,out):
    assert ds=='D03';out.mkdir(parents=True,exist_ok=True);meta=verify_runtime(ds,rt)
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(rt/f)==meta[k]
    m,ref,labels,epochs,poses,pred,status=load(ds,ev,run,score);assert meta['map_sha256']==m['map_sha256']
    fixed={};origin=epochs[0]
    for t in epochs:fixed.setdefault((t-origin)//10**9,t)
    desired=set(fixed.values());times=np.array(sorted(ref),dtype=np.int64);origin0=int(times[0]);tsec=(times-origin0)/1e9
    refs=np.array([ref[int(t)] for t in times]);interp=Slerp(tsec,Rotation.from_quat(refs[:,3:]));tree=cKDTree(read_pcd(rt/'map.pcd'));rec=[]
    with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        for t,bag in db.execute('SELECT stamp_ns,data FROM packets WHERE topic=? ORDER BY seq',(meta['s1_cloud_topic'],)):
            if t not in desired:continue
            raw,offset=xyz(ds,bag,t);finite=np.isfinite(raw).all(1);p=raw[finite];off=offset[finite];rr=np.linalg.norm(p,axis=1);good=(rr>=.3)&(rr<=80.)
            p=p[good];off=off[good];n=len(p)
            d=dict(stamp_ns=t,native_class=labels[t]['class'],range_points=n,sampled_points=0,deskew_points=0)
            if not n:rec.append(d);continue
            ids=np.linspace(0,n-1,min(2048,n),dtype=int);p=p[ids];off=off[ids];pt=t+off.astype(np.int64);d['sampled_points']=len(p)
            # No extrapolation and no interpolation across reference gaps >150 ms.
            k=np.searchsorted(times,pt,side='right');good=(k>0)&(k<len(times));j=np.clip(k,1,len(times)-1)
            good &= ((times[j]-times[j-1])<=150_000_000)
            p=p[good];pt=pt[good];d['deskew_points']=len(p)
            if len(p)<32:rec.append(d);continue
            ps=(pt-origin0)/1e9;q=interp(ps)
            trans=np.column_stack([np.interp(ps,tsec,refs[:,i]) for i in range(3)])
            refp=ref[t];R=Rotation.from_quat(refp[3:]);dewarp=R.inv().apply(q.apply(p)+trans-refp[:3])
            d['reference_rigid']=support(tree,p,refp[:3],R);d['reference_deskew']=support(tree,dewarp,refp[:3],R)
            if t in poses:
                npv=poses[t];N=Rotation.from_quat(npv[3:])
                d['native_rigid']=support(tree,p,npv[:3],N);d['native_deskew']=support(tree,dewarp,npv[:3],N)
            best=(-1.,None)
            for dx,dy,dyaw in OFFSETS:
                v=support(tree,dewarp,refp[:3]+[dx,dy,0],Rotation.from_euler('z',dyaw,degrees=True)*R)
                if v>best[0]:best=(v,(dx,dy,dyaw))
            d.update(perturbed_best_support=best[0],perturbed_dx_m=best[1][0],perturbed_dy_m=best[1][1],perturbed_yaw_deg=best[1][2]);rec.append(d)
    assert set(v['stamp_ns'] for v in rec)==desired
    cols=sorted(set().union(*(r.keys() for r in rec)))
    with (out/'alias.csv').open('w') as f:w=csv.DictWriter(f,fieldnames=cols);w.writeheader();w.writerows(rec)
    group=defaultdict(list)
    for v in rec:
        if 'reference_deskew' not in v:continue
        group[v['native_class']+':reference_deskew_gain'].append(v['reference_deskew']-v['reference_rigid'])
        group[v['native_class']+':best_perturb_minus_reference'].append(v['perturbed_best_support']-v['reference_deskew'])
        if 'native_deskew' in v:group[v['native_class']+':native_minus_reference_deskew'].append(v['native_deskew']-v['reference_deskew'])
    result=dict(stage='E06-B2-E5-F4',dataset=ds,samples=len(rec),qualified=sum('reference_deskew' in v for v in rec),groups={k:dict(n=len(v),p10_p50_p90=np.percentile(v,[10,50,90]).tolist(),positive=sum(x>0 for x in v)) for k,v in group.items()},fixed_perturbations=OFFSETS,alias_sha256=sha(out/'alias.csv'),qualification='reference interpolation used ONLY in evaluator, max 150 ms bracket, no extrapolation; same point subset for reference/native and rigid/deskew; geometric support proxy and finite perturbations, not global search or qualification',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(result,flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
