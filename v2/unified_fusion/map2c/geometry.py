"""Reference-free coverage decomposition and shadow robust point-to-point replay.

No GNSS, survey reference, HF state or archived map measurements used for
matching. No emitted map observation and no change to existing admission gate.
"""
import collections as C,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2a1'))
from matcher import g,estimate,selftest
P=g.read(U/'map1c3b3/LOCAL_PLAN.json')
A=np.array(g.read(U/'map1c2b/B1_CI_REPORT.json')['T_map_recorded_lio'])
def delta(a,b):
    return dict(position_m=float(np.linalg.norm(a[:3,3]-b[:3,3])),
                rotation_deg=float(np.degrees(Rotation.from_matrix(a[:3,:3].T@b[:3,:3]).magnitude())))
def support(m,x,T):
    z=g.apply(T,x);d,i=m.k.query(z,k=1,workers=2);near=d<.5;planar=near&m.ok[i]
    keep,J,r=m.rows(x,T);assert np.array_equal(keep,planar)
    return dict(points=len(x),outside_map_distance=int((~near).sum()),near_nonplanar=int((near&~m.ok[i]).sum()),
        near_planar=int(planar.sum()),near_fraction=float(near.mean()),plane_fraction=float(planar.mean()),
        conditional_plane_fraction=float(planar.sum()/near.sum()) if near.any() else None,
        distance_p50_m=float(np.median(d)),distance_p95_m=float(np.quantile(d,.95)),
        plane_rms_m=float(np.sqrt(np.mean(r*r))) if len(r) else None,
        full_rank=bool(g.good(J)),rank_eigenvalues=g.eig(J).tolist() if len(J) else None)
class Capture:
    def __init__(self,m):self.m=m
    def rows(self,x,T):
        self.T=T.copy();return self.m.rows(x,T)
def baseline(m,raw,seed,old):
    c=Capture(m);T,s=estimate(c,raw,seed);assert s['reason']==old['geometry']['reason'],(s,old['geometry'])
    for k,v in old['geometry'].items():
        if isinstance(v,(int,float,list)):assert np.allclose(s[k],v,atol=1e-7,rtol=1e-5),(k,s[k],v)
    if T is not None:
        assert old['reason']=='published' and np.max(abs(T-np.array(old['T_map_imu'])))<1e-6
    return c.T,s
def point_icp(m,x,seed):
    """Robust rigid point-to-point ICP, 0.5m NN radius, Huber 0.10m, 10 iterations.
    Independent of baseline plane correspondence solver. No future data.
    """
    T=seed.copy()
    if len(x)<80:return None,dict(reason='too_few')
    def update(T):
        z=g.apply(T,x);d,i=m.k.query(z,k=1,workers=2);k=d<.5
        if k.sum()<80:return None
        a=z[k];b=m.x[i[k]];w=np.minimum(1.,.1/np.maximum(d[k],1e-12));w/=w.sum()
        ac=w@a;bc=w@b;u,s,v=np.linalg.svd(((a-ac)*w[:,None]).T@(b-bc))
        D=np.eye(3);D[2,2]=np.linalg.det(v.T@u.T);R=v.T@D@u.T
        Z=T.copy();Z[:3,:3]=R@T[:3,:3];Z[:3,3]=R@(T[:3,3]-ac)+bc
        return Z
    for i in range(10):
        V=update(T)
        if V is None:return None,dict(reason='no_overlap')
        step=delta(T,V);T=V
        if step['position_m']<1e-6 and step['rotation_deg']<1e-4:break
    V=update(T)
    if V is None:return None,dict(reason='no_overlap_final')
    step=delta(T,V);change=delta(seed,T)
    reason='converged'
    if step['position_m']>.02 or step['rotation_deg']>np.degrees(.02):reason='not_converged'
    elif change['position_m']>.5 or change['rotation_deg']>10:reason='seed_disagreement'
    return T,dict(reason=reason,iterations=i+1,final_step=step,correction=change)
def split_audit(m,x,seed,full):
    # Disjoint 1m source blocks, independent fitting from identical causal seed.
    mask=(np.floor(x).astype(np.int64).sum(axis=1)%2)==0
    a,b=x[mask],x[~mask];ta,sa=point_icp(m,a,seed);tb,sb=point_icp(m,b,seed)
    if ta is None or tb is None:return dict(pass_shadow=False,split_a=sa,split_b=sb)
    # Cross-evaluation: A solution tested only on B points, and vice versa.
    ab=support(m,b,ta);ba=support(m,a,tb);d=delta(ta,tb)
    fa=support(m,a,full);fb=support(m,b,full)
    # A deliberately conservative exploratory test; not a production gate.
    # The old unconditional 40% gate is separately reported, not relaxed.
    def held(v):
        return (v['full_rank'] and v['near_planar']>=80 and v['near_fraction']>=.4 and
                v['conditional_plane_fraction']>=.4 and v['plane_rms_m']<=.15)
    gate=(sa['reason']==sb['reason']=='converged' and d['position_m']<=.10 and d['rotation_deg']<=2.
          and all(held(v) for v in (ab,ba,fa,fb)))
    return dict(pass_shadow=bool(gate),split_a=sa,split_b=sb,disagreement=d,cross_ab=ab,cross_ba=ba,full_a=fa,full_b=fb)
def load(root,arm):
    # Immutable source artifacts and exact runtime roster/causal seeds.
    full=g.fetch('full',root);query=g.fetch('query',root);fixed=g.fetch('fixed',root)
    g.ck(full/'map.pcd',g.LOCK['map_sha256']);g.ck(fixed/'sensor/local.txt',g.LOCK['local_sha256'])
    man=g.read(full/'manifest.json');assert man['source_sequence']=='construction_seq1' and not man['query_data_used_for_retention']
    jobs=g.read(query/'jobs.json');assert len(jobs['jobs'])==566 and not jobs['query_truth_read'] and not jobs['precomputed_seeds_included']
    roster=[j for j in jobs['jobs'] if int(j['source_ns'])>P['approval_ns'] and int(j['release_ns'])<=P['end_imu_ns']-500_000_000]
    live=[json.loads(l) for l in (arm/'run/producer.jsonl').open()]
    assert len(roster)==len(live)==562 and [int(j['source_ns']) for j in roster]==[r['source_ns'] for r in live]
    recorded={int(t):np.array(v,float) for t,*v in (l.split() for l in (fixed/'sensor/local.txt').open())}
    for j,r in zip(roster,live):
        t=int(j['source_ns']);assert r['seed_lio_ns']==t and r['source_scan_sha256']==j['scan_sha256']
        v=recorded[t];v[3:]/=np.linalg.norm(v[3:]);assert np.max(abs(A@g.pose(v)-np.array(r['seed_T_map_imu'])))<1e-7
    return query,roster,live,g.Map(full/'map.pcd')
def summarize(rows,mode):
    counts=C.Counter(r['baseline_reason'] for r in rows);out=dict(count=len(rows),baseline_reasons=dict(counts),groups={})
    for reason in sorted(counts):
        group=[r for r in rows if r['baseline_reason']==reason]
        if mode=='diagnostic':
            for key in ('seed_support','terminal_support'):
                z=[r[key] for r in group]
                out['groups'].setdefault(reason,{})[key]=dict(
                    mean_outside_fraction=float(np.mean([v['outside_map_distance']/v['points'] for v in z])),
                    mean_near_nonplanar_fraction=float(np.mean([v['near_nonplanar']/v['points'] for v in z])),
                    mean_planar_fraction=float(np.mean([v['plane_fraction'] for v in z])),
                    full_rank=sum(v['full_rank'] for v in z))
            # Count which observed rejects would also fail the unchanged residual,
            # innovation or convergence guards; never use these counts for admission.
            valid=[r for r in group if 'fraction' in r['baseline_stats']]
            out['groups'][reason]['other_guards_pass']=sum(
                v['baseline_stats']['plane_rms_m']<=.15 and
                v['baseline_stats']['correction_m']<=.5 and
                v['baseline_stats']['correction_rad']<=np.deg2rad(10) and
                v['baseline_stats']['final_step_m']<=.02 and
                v['baseline_stats']['final_step_rad']<=.02 for v in valid)
        else:
            out['groups'][reason]=dict(point_solver=dict(C.Counter(r['point_solver']['reason'] for r in group)),
                original_gate_pass=sum(r['original_geometry_gate'] for r in group),
                split_shadow_pass=sum(r['shadow_pass'] for r in group))
    if mode=='diagnostic':
        segments=[];start=None
        for i,r in enumerate(rows+[{'baseline_reason':'accepted'}]):
            if r['baseline_reason']!='accepted' and start is None:start=i
            if r['baseline_reason']=='accepted' and start is not None:
                segments.append(dict(count=i-start,start_ns=rows[start]['source_ns'],end_ns=rows[i-1]['source_ns'],
                    duration_s=(rows[i-1]['source_ns']-rows[start]['source_ns'])/1e9));start=None
        out['longest_reject_run']=max(segments,key=lambda k:k['duration_s']) if segments else None
    else:
        out['shadow_pass']=sum(r['shadow_pass'] for r in rows)
        out['original_gate_pass']=sum(r['original_geometry_gate'] for r in rows)
        out['offline_compute_ms_p95']=float(np.quantile([r['compute_ms'] for r in rows],.95))
    return out
def run(root,arm,out,mode,shard):
    query,roster,live,m=load(root,arm);selftest()
    # Test gross no-overlap and plane rank before processing any trial.
    x=g.ds(g.scan(query/'scans'/roster[0]['scan']));seed=np.array(live[0]['seed_T_map_imu'])
    bad=seed.copy();bad[:3,3]+=10000;assert point_icp(m,x,bad)[0] is None
    n=len(roster);indices=range(n) if mode=='diagnostic' else range(shard*n//2,(shard+1)*n//2)
    rows=[]
    for i in indices:
        j=roster[i];old=live[i];scan=query/'scans'/j['scan'];g.ck(scan,j['scan_sha256'])
        raw=g.scan(scan);x=g.ds(raw);seed=np.array(old['seed_T_map_imu'])
        r=dict(index=i,source_ns=int(j['source_ns']),scan_sha256=j['scan_sha256'],baseline_reason=old['geometry']['reason'])
        if mode=='diagnostic':
            T,s=baseline(m,raw,seed,old)
            r.update(seed_support=support(m,x,seed),terminal_support=support(m,x,T),baseline_stats=s,
                     terminal_correction=delta(seed,T))
        else:
            begin=time.monotonic();T,s=point_icp(m,x,seed)
            r.update(point_solver=s,original_geometry_gate=False,shadow_pass=False)
            if T is not None:
                v=support(m,x,T);r['full_geometry']=v;r['candidate_T_map_imu']=T.tolist()
                r['original_geometry_gate']=bool(s['reason']=='converged' and v['full_rank'] and v['plane_fraction']>=.4 and v['plane_rms_m']<=.15)
                split=split_audit(m,x,seed,T);r['split']=split
                r['shadow_pass']=bool(s['reason']=='converged' and v['full_rank'] and split['pass_shadow'])
                if old['reason']=='published':r['delta_to_live_baseline']=delta(T,np.array(old['T_map_imu']))
            r['compute_ms']=(time.monotonic()-begin)*1000
        rows.append(r)
    out.mkdir(parents=True,exist_ok=True);g.write(out/'rows.json',rows)
    result=dict(stage='Map-2-C1-A' if mode=='diagnostic' else 'Map-2-C1-B',mode=mode,shard=shard,
        source_run=52500694524,summary=summarize(rows,mode),source_roster_count=n,
        truth_read=False,gnss_used=False,hf_feedback=False,emitted_factors=0,promotion=False)
    g.write(out/'report.json',result);print(json.dumps(result,indent=2,allow_nan=False))
def merge(root,out):
    rows=[]
    for i in range(2):
        r=g.read(root/str(i)/'report.json');assert r['shard']==i and r['source_run']==52500694524 and r['emitted_factors']==0 and not r['promotion']
        a=g.read(root/str(i)/'rows.json');assert summarize(a,'shadow')==r['summary'];rows+=a
    assert [r['index'] for r in rows]==list(range(562)) and len({r['source_ns'] for r in rows})==562
    out.mkdir(parents=True,exist_ok=True);g.write(out/'rows.json',rows)
    r=dict(stage='Map-2-C1-B',summary=summarize(rows,'shadow'),seen_all_562=True,truth_read=False,emitted_factors=0,promotion=False)
    g.write(out/'report.json',r);print(json.dumps(r,indent=2))
if __name__=='__main__':
    if sys.argv[1]=='merge':merge(*map(Path,sys.argv[2:]))
    else:
        mode=sys.argv[1];assert mode in ('diagnostic','shadow')
        run(*map(Path,sys.argv[2:5]),mode,int(sys.argv[5]))
