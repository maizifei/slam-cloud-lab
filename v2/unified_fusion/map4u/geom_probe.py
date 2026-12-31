"""Source-only coverage/density and causal accumulated-scan diagnostics.
Same 47 Map-4T epochs, same causal measured-GNSS prefix seed; no truth,
no rank/support threshold change and no map factor admission."""
import sys,collections
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4s'))
from geom_assets import verify_tape,scan_rows,pcd,voxel,write_pcd,sha
from contracts import read,write
sys.path.insert(0,str(H.parent/'map2e'))
from guard import GuardModels,solve_guard,split
from geometry import support,g
def pose(q):
    T=np.eye(4);T[:3,:3]=Rotation.from_quat(q[3:]).as_matrix();T[:3,3]=q[:3];return T
def build(source,m,span,d,out):
    ar=scan_rows(source)
    if span is not None:ar=[r for r in ar if r[1]<=ar[0][1]+int(span*1e9)]
    xs=[];ws=[];raw=0
    for p,t,q in ar:
        a=g.apply(pose(q),pcd(p));raw+=len(a);b,w=voxel(a,np.ones(len(a)),d);xs.append(b);ws.append(w)
    xyz,w=voxel(np.concatenate(xs),np.concatenate(ws),d);assert int(w.sum())==raw and len(xyz)>10000
    write_pcd(out,xyz)
    return dict(source_scan_count=len(ar),raw_points=raw,map_points=len(xyz),voxel_m=d,source_span_s=span,map_sha256=sha(out))
def run(mode,source,query,shadow,full,out):
    sm=verify_tape(source,'stadtgarten_seq1');qm=verify_tape(query,'stadtgarten_seq2');old=read(shadow/'report.json');f=read(full/'report.json')
    assert old['source_manifest_sha256']==f['source_manifest_sha256']==sha(source/'source-manifest.json') and old['query_manifest_sha256']==sha(query/'source-manifest.json')
    assert old['attempts']==47 and old['accepted']==0 and old['reason_counts']=={'rank':47} and not old['global_map_admission']
    assert sha(shadow/'prefix_map.pcd')==old['map_sha256'] and sha(full/'map.pcd')==f['map_sha256']
    out.mkdir(parents=True,exist_ok=True)
    A=np.linalg.inv(np.array(old['source_prefix_gnss']['T_target_map']))@np.array(old['query_seed']['T_target_map'])
    arr=scan_rows(query);idx={t:i for i,(p,t,q) in enumerate(arr)}
    variants=[]
    if mode=='coverage':
        variants=[('prefix120_v025',shadow/'prefix_map.pcd',dict(map_points=old['map_points'],map_sha256=old['map_sha256']),[1,5,15]),('full_v025',full/'map.pcd',dict(map_points=f['point_count'],map_sha256=f['map_sha256']),[1,5,15])]
    elif mode=='density':
        for name,span in [('prefix300_v015',300),('full_v015',None)]:
            p=out/(name+'.pcd');info=build(source,sm,span,.15,p);variants.append((name,p,info,[1,5,15]))
    else:raise ValueError(mode)
    res={}
    for name,mp,stat,ns in variants:
        model=GuardModels(mp);rr={}
        for n in ns:
            rows=[]
            for oldrow in old['rows']:
                i=idx[oldrow['source_ns']];p,t,q=arr[i];T=pose(q);seed=A@T
                assert t>old['query_seed_available_ns'] and np.max(abs(seed[:3,3]-oldrow['seed_position_m']))<1e-7
                start=max(0,i-n+1);parts=arr[start:i+1];assert all(z[1]<=t for z in parts)
                x=np.concatenate([g.apply(np.linalg.inv(T)@pose(v),pcd(f)) for f,ts,v in parts]) if n>1 else pcd(p)
                u=g.ds(x);a=support(model.base,u,seed);b=support(model.model,u,seed)
                X,rec=solve_guard(model,x,seed);check=split(model.model if rec['route']=='MS-fallback' else model.base,x,seed) if X is not None else None
                z=dict(source_ns=int(t),scan_count=len(parts),accumulation_span_s=(t-parts[0][1])/1e9,seed_base=a,seed_multiscale=b,decision=rec,accepted=X is not None,independent_split_pass=bool(check and check['passed']),independent_split=check)
                if X is not None:z['T_map_imu']=X.tolist()
                rows.append(z)
            c=dict(collections.Counter(z['decision']['reason'] for z in rows));rr[str(n)]=dict(count=len(rows),reasons=c,accepted=sum(z['accepted'] for z in rows),split_pass=sum(z['independent_split_pass'] for z in rows),seed_rank_pass=sum(z['seed_base']['full_rank'] for z in rows),median_near_fraction=float(np.median([z['seed_base']['near_fraction'] for z in rows])),median_plane_points=float(np.median([z['seed_base']['near_planar'] for z in rows])),rows=rows)
            print(name,n,c,rr[str(n)]['median_near_fraction'],flush=True)
            if name=='prefix120_v025' and n==1:assert c==old['reason_counts']
        res[name]=dict(map=stat,normal_stats=model.stats(),accumulation=rr)
        del model
    write(out/'report.json',dict(stage='Map-4U-Stadtgarten-geometry-'+mode,source_manifest_sha256=sha(source/'source-manifest.json'),query_manifest_sha256=sha(query/'source-manifest.json'),original_shadow_sha256=sha(shadow/'report.json'),same_47_epochs=True,causal_accumulation=True,no_query_reference=True,global_georef_qualified=False,actual_HF_admission=False,Map4T_negative_preserved=True,unchanged_matcher_thresholds=True,variants=res,promotion=False,formal_accuracy=False))
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
