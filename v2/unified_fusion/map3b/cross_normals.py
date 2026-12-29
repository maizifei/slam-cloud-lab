"""Independent D03/D04 map-only normal radius diagnostic, same past-twist 1 Hz roster.

Only prior runtime's map, original raw scans, one known seed and the
qualified causal external LIO source are mounted in this job. Approximate causal deskew,
no HF, no subsequent reference, no re-anchoring or query pose fitting.
"""
import collections as C,json,sqlite3,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2e'))
from guard import GuardModels,solve_guard,solve,g,estimate,POLICY,split,delta
from geometry import support
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
ADAPT='MS-radius-1.3-shadow'
MODELS=(POLICY,ADAPT)
def select(queries,seed):
    # Fixed rate by source timestamp, regardless of geometry and reference.
    out=[];next_ns=seed+1_000_000_000
    for t,bag in queries:
        if t>=next_ns:out.append((t,bag));next_ns=t+1_000_000_000
    assert len(out)>40 and all(b[0]-a[0]>=1_000_000_000 for a,b in zip(out,out[1:]))
    return out
def normalized(v):
    x=np.array(v,float);assert x.shape==(7,) and np.isfinite(x).all()
    assert abs(np.linalg.norm(x[3:])-1)<.01
    x[3:]/=np.linalg.norm(x[3:]);return g.pose(x)
def match(m,k,x,T):
    if k=='K12':return estimate(m.base,x,T)
    if k==POLICY:return solve_guard(m,x,T)
    return solve(SimpleNamespace(policy=k,base=m.base,fine=m.fine,model=m.model if k=='MS12-6' else m.fine),x,T)
def twist(x,offset,q,rows,ext):
    # Both poses must have been delivered by the original cloud bag arrival and
    # have measurement stamps no later than the chosen causal seed source.
    t=q['source_stamp_ns'];deadline=q['source_deadline_mono_ns']
    good=[r for r in rows if r['stamp_ns']<=t and r['recv_mono_ns']<=deadline]
    assert good and good[-1]['stamp_ns']==t
    earlier=[r for r in good[:-1] if 10_000_000<=t-r['stamp_ns']<=150_000_000]
    if not earlier:return x,dict(applied=False,reason='no_causal_pair')
    a,b=earlier[-1],good[-1];d=(b['stamp_ns']-a['stamp_ns'])*1e-9
    def lidar(r):
        v=np.array(r['pose'],float);R=Rotation.from_quat(v[3:])
        return v[:3]+R.apply(ext[:3]),R*Rotation.from_matrix(ext[3:].reshape(3,3))
    p0,R0=lidar(a);p1,R1=lidar(b)
    v=R1.inv().apply(p1-p0)/d;w=(R0.inv()*R1).as_rotvec()/d
    if np.linalg.norm(v)>10 or np.linalg.norm(w)>np.pi or np.max(offset)>200_000_000:
        return x,dict(applied=False,reason='diagnostic_twist_or_offset_bound')
    dt=offset.astype(float)*1e-9;T=Rotation.from_rotvec(dt[:,None]*w[None,:]).apply(x)+dt[:,None]*v[None,:]
    return T,dict(applied=True,source0_ns=a['stamp_ns'],source1_ns=b['stamp_ns'],delivered0_ns=a['recv_mono_ns'],delivered1_ns=b['recv_mono_ns'],
        deadline_ns=deadline,linear_speed_mps=float(np.linalg.norm(v)),angular_deg_s=float(np.degrees(np.linalg.norm(w))),max_offset_ms=float(np.max(dt)*1e3))
class Adapted(g.Map):
    def __init__(self,old):
        # Preserve every valid normal and its center in the existing MS model.
        # Only invalid map points are reconsidered with predeclared larger
        # physical neighborhood, same eigenratio and variance gates.
        self.x=old.x;self.k=old.k;self.ok=old.ok.copy();self.n=old.n.copy();self.center=old.center.copy()
        self.diagnostics={}
        for k in (12,6,24):
            rest=np.flatnonzero(~self.ok);c=C.Counter()
            for i in range(0,len(rest),32768):
                ix=rest[i:i+32768];d,ii=self.k.query(self.x[ix],k=k,workers=2)
                q=self.x[ii];center=q.mean(axis=1);q-=center[:,None,:]
                v,u=np.linalg.eigh(np.einsum('nki,nkj->nij',q,q)/k)
                radius=d[:,-1]<1.3;variance=v[:,1]>1e-6;planar=v[:,0]<.15*v[:,1];ok=radius&variance&planar
                self.ok[ix[ok]]=True;self.n[ix[ok]]=u[ok,:,0];self.center[ix[ok]]=center[ok]
                c.update(examined=len(ix),radius_reject=int((~radius).sum()),variance_reject=int((radius&~variance).sum()),
                    eigenratio_reject=int((radius&variance&~planar).sum()),new_valid=int(ok.sum()))
            self.diagnostics[str(k)]=dict(c)
        assert np.array_equal(self.n[old.ok],old.n[old.ok]) and np.array_equal(self.center[old.ok],old.center[old.ok])
        self.diagnostics['summary']=dict(original_valid=int(old.ok.sum()),adaptive_valid=int(self.ok.sum()),points=len(self.x),radius_m=1.3,eigenratio=.15)
def adapt_match(model,pts,T,V,v):
    if V is not None:return V,dict(reason='accepted',route='original_guard',primary_reason=v['reason'])
    if v['reason'] not in ('support','rank','rank_final'):
        return None,dict(reason=v['reason'],route='original_rejection',primary_reason=v['reason'])
    A,a=estimate(model,pts,T)
    z=dict(a,route='extended_map_neighborhood',primary_reason=v['reason'])
    if A is None:return None,z
    c=split(model,pts,T);z['split']=c
    if not c['passed']:return None,dict(z,reason='split_reject')
    return A,z
def run(ds,runtime,lio,prior,out):
    assert ds in ('D03','D04')
    # Read pinned prior-map adapters, not a moving branch. This imports only
    # pure functions for causal LIO and raw scan decoding, not an evaluator.
    sys.path.insert(0,str(prior/'v2/prior_map_benchmark'))
    from e06_b2c_causal import from_artifact
    from e06_b2e3b_overlap import custom,pc2
    L=g.read(U/'map2e/CROSS_LOCK.json');meta=L[ds]
    assert {p.name for p in runtime.iterdir()}=={'map.pcd','tape.sqlite','seed.json','manifest.json'}
    assert receipt.sha(runtime/'manifest.json')==meta['manifest_sha256']
    m=g.read(runtime/'manifest.json');s=g.read(runtime/'seed.json')
    assert m==meta['manifest'] and m['dataset']==s['dataset']==ds and m['diagnostic_only']
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert receipt.sha(runtime/f)==m[k]
    seed=int(s['stamp_ns']);topic=m['s1_cloud_topic']
    out.mkdir(parents=True,exist_ok=True)
    if ds=='D04':
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        queries=list(db.execute('SELECT stamp_ns,bag_ns FROM packets WHERE topic=? AND stamp_ns>=? ORDER BY seq',(topic,seed)))
        assert len(queries)=={'D03':1120,'D04':433}[ds] and queries[0][0]==seed
        assert all(a[0]<b[0] and a[1]<=b[1] for a,b in zip(queries,queries[1:]))
        plan,miss,_=from_artifact(ds,lio,m,meta['manifest_sha256'],queries)
        # Prior S1 exact frozen causal plan was complete; don't invent future seeds.
        assert not miss and len(plan)==len(queries) and seed in plan
        past=[json.loads(x) for x in (lio/'imu-odom.jsonl').open()]
        ext=np.asarray(yaml.safe_load((lio/'params.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu'])
        A=normalized(s['pose_xyzw'])@np.linalg.inv(normalized(plan[seed]['pose']))
        roster=select(queries,seed);want=dict(roster)
        models=GuardModels(runtime/'map.pcd');stats=models.stats();adapted=Adapted(models.model);stats['extended_map_normals']=adapted.diagnostics
        rows=[]
        for t,bag,data in db.execute('SELECT stamp_ns,bag_ns,data FROM packets WHERE topic=? AND stamp_ns>? ORDER BY seq',(topic,seed)):
            if t not in want:continue
            assert want[t]==bag
            q=plan[t];assert q['source_stamp_ns']<=t and q['source_recv_mono_ns']<=q['source_deadline_mono_ns'] and 0<=q['source_age_ns']<=100_000_000
            xyz,offset=custom(data,t) if ds=='D03' else pc2(deserialize_message(data,PointCloud2),t)
            assert len(xyz)==len(offset) and len(xyz)>100
            pts=np.asarray(xyz,dtype=float);valid=np.isfinite(pts).all(axis=1);pts=pts[valid];offset=np.asarray(offset)[valid]
            assert len(pts)>100 and len(offset)==len(pts)
            raw=g.ds(pts);comp,tw=twist(pts,offset,q,past,ext);pts=g.ds(comp);T=A@normalized(q['pose'])
            row=dict(stamp_ns=t,bag_ns=bag,source_stamp_ns=q['source_stamp_ns'],source_age_ns=q['source_age_ns'],
                cloud_cdr_sha256=__import__('hashlib').sha256(data).hexdigest(),raw_points=len(xyz),voxel_points=len(pts),seed_pose=T.tolist(),methods={},twist=tw,
                seed_support={mode:{k:support(m,x,T) for k,m in [('K12',models.base),('MS12-6',models.model),('MS-radius-1.3-shadow',adapted)]} for mode,x in [('rigid',raw),('causal_twist',pts)]})
            start=time.monotonic();V,v=match(models,POLICY,pts,T);base_ms=(time.monotonic()-start)*1000
            row['methods'][POLICY]=dict(reason=v['reason'],compute_ms=base_ms,pose=V.tolist() if V is not None else None,
                route=v['route'],primary_reason=v['primary_reason'],split_pass=v.get('split',{}).get('passed'))
            start=time.monotonic();A2,a=adapt_match(adapted,pts,T,V,v)
            row['methods'][ADAPT]=dict(reason=a['reason'],compute_ms=base_ms+(time.monotonic()-start)*1000,pose=A2.tolist() if A2 is not None else None,
                route=a['route'],primary_reason=a['primary_reason'],split_pass=a.get('split',{}).get('passed'))
            if A2 is not None and V is None:
                assert a['split']['passed'];row['new_shadow_small_probes']=[]
                for sign in (-1,1):
                    Z=T.copy();Z[:3,3]+=sign*.15*T[:3,0]
                    Z[:3,:3]=Rotation.from_euler('z',sign*3,degrees=True).as_matrix()@T[:3,:3]
                    W,b=match(models,POLICY,pts,Z);B2,c=adapt_match(adapted,pts,Z,W,b)
                    row['new_shadow_small_probes'].append(dict(reason=c['reason'],delta=delta(A2,B2) if B2 is not None else None))
            if len(rows)%6==0:
                Z=T.copy();Z[:3,3]+=5*T[:3,0]
                W,b=match(models,POLICY,pts,Z);B2,c=adapt_match(adapted,pts,Z,W,b)
                row['wrong_seed']=dict(baseline=b['reason'],adaptive=c['reason'],delta=delta(A2,B2) if A2 is not None and B2 is not None else None)
            rows.append(row)
        assert [r['stamp_ns'] for r in rows]==list(want)
    assert receipt.sha(runtime/'map.pcd')==m['map_sha256']
    summary={k:dict(accepted=sum(r['methods'][k]['reason']=='accepted' for r in rows),reasons=dict(C.Counter(r['methods'][k]['reason'] for r in rows)),
        diagnostic_compute_ms_p95=float(np.quantile([r['methods'][k]['compute_ms'] for r in rows],.95))) for k in MODELS}
    g.write(out/'rows.json',rows);g.write(out/'report.json',dict(stage='Map-2-C2-D-R2-normal-radius-shadow',dataset=ds,
        source_manifest_sha256=meta['manifest_sha256'],map_sha256=m['map_sha256'],seed_stamp_ns=seed,seed_only_reference_initialization=True,
        full_postseed_source_count_including_seed=len(queries),sampled=len(rows),cadence='at least 1s source gap; first at/after seed+1s',
        source_pose_policy='original frozen LIO causal ZOH (<=100ms); once map bridge from known seed',
        model=stats,summary=summary,raw_header_rigid=False,deskewed=False,approximate_past_twist=True,twist_applied=sum(x['twist']['applied'] for x in rows),source_seed_unchanged=True,query_truth_read=False,hf_used=False,gnss_used=False,
        formal_accuracy=False,promotion=False,extended_normal_radius_shadow=True,rank_recovery_is_diagnostic_only=True,
        emitted_factors=0,new_shadow_accepted=sum(r['methods'][ADAPT]['reason']=='accepted' and r['methods'][POLICY]['reason']!='accepted' for r in rows),
        wrong_seed_probe_count=sum('wrong_seed' in r for r in rows),wrong_seed_adaptive_accepted=sum(r.get('wrong_seed',{}).get('adaptive')=='accepted' for r in rows)))
    print(ds,json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))


