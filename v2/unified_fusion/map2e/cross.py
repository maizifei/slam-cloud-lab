"""Independent D03/D04 frozen *header-rigid* diagnostic at 1 Hz.

Only prior runtime's map, original raw scans, one known seed and the
qualified causal external LIO source are mounted in this job. No deskew,
no HF, no subsequent reference, no re-anchoring or query pose fitting.
"""
import collections as C,json,sqlite3,sys,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from guard import GuardModels,solve_guard,solve,g,estimate,POLICY
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
MODELS=('K12','K6','K12-K6-guard','MS12-6',POLICY)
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
def run(ds,runtime,lio,prior,out):
    assert ds in ('D03','D04')
    # Read pinned prior-map adapters, not a moving branch. This imports only
    # pure functions for causal LIO and raw scan decoding, not an evaluator.
    sys.path.insert(0,str(prior/'v2/prior_map_benchmark'))
    from e06_b2c_causal import from_artifact
    from e06_b2e3b_overlap import custom,pc2
    L=g.read(H/'CROSS_LOCK.json');meta=L[ds]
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
        A=normalized(s['pose_xyzw'])@np.linalg.inv(normalized(plan[seed]['pose']))
        roster=select(queries,seed);want=dict(roster)
        models=GuardModels(runtime/'map.pcd');stats=models.stats()
        rows=[]
        for t,bag,data in db.execute('SELECT stamp_ns,bag_ns,data FROM packets WHERE topic=? AND stamp_ns>? ORDER BY seq',(topic,seed)):
            if t not in want:continue
            assert want[t]==bag
            q=plan[t];assert q['source_stamp_ns']<=t and q['source_recv_mono_ns']<=q['source_deadline_mono_ns'] and 0<=q['source_age_ns']<=100_000_000
            xyz,offset=custom(data,t) if ds=='D03' else pc2(deserialize_message(data,PointCloud2),t)
            assert len(xyz)==len(offset) and len(xyz)>100
            pts=np.asarray(xyz,dtype=float);pts=pts[np.isfinite(pts).all(axis=1)]
            assert len(pts)>100
            # Once-per-voxel is the original matcher preprocessing.
            pts=g.ds(pts);T=A@normalized(q['pose'])
            row=dict(stamp_ns=t,bag_ns=bag,source_stamp_ns=q['source_stamp_ns'],source_age_ns=q['source_age_ns'],
                cloud_cdr_sha256=__import__('hashlib').sha256(data).hexdigest(),raw_points=len(xyz),voxel_points=len(pts),seed_pose=T.tolist(),methods={})
            for k in MODELS:
                start=time.monotonic();V,v=match(models,k,pts,T)
                row['methods'][k]=dict(reason=v['reason'],compute_ms=(time.monotonic()-start)*1000,pose=V.tolist() if V is not None else None)
                if k==POLICY:row['methods'][k].update(route=v['route'],primary_reason=v['primary_reason'],split_pass=v.get('split',{}).get('passed'))
            rows.append(row)
        assert [r['stamp_ns'] for r in rows]==list(want)
    assert receipt.sha(runtime/'map.pcd')==m['map_sha256']
    summary={k:dict(accepted=sum(r['methods'][k]['reason']=='accepted' for r in rows),reasons=dict(C.Counter(r['methods'][k]['reason'] for r in rows)),
        diagnostic_compute_ms_p95=float(np.quantile([r['methods'][k]['compute_ms'] for r in rows],.95))) for k in MODELS}
    g.write(out/'rows.json',rows);g.write(out/'report.json',dict(stage='Map-2-C2-D-cross-scene-shadow',dataset=ds,
        source_manifest_sha256=meta['manifest_sha256'],map_sha256=m['map_sha256'],seed_stamp_ns=seed,seed_only_reference_initialization=True,
        full_postseed_source_count_including_seed=len(queries),sampled=len(rows),cadence='at least 1s source gap; first at/after seed+1s',
        source_pose_policy='original frozen LIO causal ZOH (<=100ms); once map bridge from known seed',
        model=stats,summary=summary,raw_header_rigid=True,deskewed=False,query_truth_read=False,hf_used=False,gnss_used=False,
        formal_accuracy=False,promotion=False))
    print(ds,json.dumps(summary,indent=2),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
