"""D04 rank-count vs Hessian-rank, coverage and shadow rescue audit.
Only archived causal seeds and original native source scans. No query truth,
no new pose export, no factor admission, unchanged original matcher.
"""
import collections as C,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4o'))
from normal_model import read,write,sha,g,GuardModels,solve_guard,estimate,split
from radius_eval import lines

def pct(a):return [float(v) for v in np.percentile(a,[5,50,95])] if len(a) else None
def stats(J):
    n=len(J);v=g.eig(J);ratio=float(v[0]/v[-1]) if v[-1]>0 else None
    return dict(planes=n,scaled_eigenvalues=v.tolist(),eigen_ratio=ratio,
                count_pass=n>=80,numerical_rank_pass=bool(v[0]>1e-8 and ratio is not None and ratio>1e-4),
                rank_gate_pass=bool(g.good(J)))
def load(native,path,prior):
    arm=prior/'arm';ap=read(arm/'anchor-plan.json');assert ap['map_sha256']==sha(path)
    old=lines(arm/'run/producer.jsonl');rr=read(arm/'roster.json')
    assert len(old)==len(rr)==676 and sum(x['geometry']['reason']=='rank' for x in old)==531
    assert [x['source_ns'] for x in old]==[x['source_ns'] for x in rr]==sorted(set(x['source_ns'] for x in rr))
    lookup={}
    for r in read(native/'native-body-roster.json'):
        if 'native_body_sha256' in r:
            k=(r['stamp_ns'],r['native_body_sha256']);assert k not in lookup;lookup[k]=r
    def xyz(a,z):
        t=a['source_ns'];assert a['seed_lio_ns']==t and a['source_scan_sha256']==z['scan_sha256']
        r=lookup[t,z['scan_sha256']];p=native/'native_trace'/f"body-{r['index']}.xyz"
        assert sha(p)==r['native_body_sha256']==z['scan_sha256']
        x=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(x)==r['points']==z['point_count'];return x
    return arm,old,rr,xyz

def diagnose(native,path,prior,out):
    arm,old,rr,xyz=load(native,path,prior);m=GuardModels(path);k=cKDTree(m.model.x[m.model.ok]);rows=[]
    for a,z in zip(old,rr):
        raw=xyz(a,z);x=g.ds(raw);S=np.asarray(a['seed_T_map_imu']);q=g.apply(S,x)
        d,i=m.base.k.query(q,k=1,workers=2);near=d<.5
        b,J,r=m.base.rows(x,S);v,K,t=m.model.rows(x,S)
        assert np.array_equal(b,near&m.base.ok[i]) and np.array_equal(v,near&m.model.ok[i])
        vd,_=k.query(q,k=1,workers=2);valid_near=vd<.5
        reason=a['geometry']['reason'];n0=stats(J);n1=stats(K)
        if reason=='rank':
            # Capture exact early gate, not an inference from the rank string.
            assert a['geometry']['route']=='K12' and a['geometry']['iterations']==0 and a['geometry']['n']==len(J) and not g.good(J)
        rows.append(dict(source_ns=a['source_ns'],baseline_reason=reason,prior_reason=a['reason'],points=len(x),
          near_count=int(near.sum()),near_fraction=float(near.mean()),distance_p50_m=float(np.median(d)),distance_p95_m=float(np.percentile(d,95)),
          primary=n0,ms=n1,primary_plane_fraction=float(b.mean()),ms_plane_fraction=float(v.mean()),
          nearest_valid_only_count=int(valid_near.sum()),nearest_valid_only_fraction=float(valid_near.mean()),
          valid_neighbor_distance_excess_p95_m=float(np.percentile(vd-d,95))))
    G={}
    for reason in sorted(set(r['baseline_reason'] for r in rows)):
        R=[r for r in rows if r['baseline_reason']==reason];G[reason]=dict(count=len(R),
           primary_planes_p05_p50_p95=pct([r['primary']['planes'] for r in R]),ms_planes_p05_p50_p95=pct([r['ms']['planes'] for r in R]),
           near_count_p05_p50_p95=pct([r['near_count'] for r in R]),near_fraction_p05_p50_p95=pct([r['near_fraction'] for r in R]),
           distance_median_p05_p50_p95_m=pct([r['distance_p50_m'] for r in R]),
           primary_count_fail=sum(not r['primary']['count_pass'] for r in R),
           even_geometric_near_below80=sum(r['near_count']<80 for r in R),
           count_limited_by_primary_mask=sum(r['near_count']>=80 and not r['primary']['count_pass'] for r in R),
           primary_count_pass_but_numerical_fail=sum(r['primary']['count_pass'] and not r['primary']['numerical_rank_pass'] for r in R),
           ms_count_pass=sum(r['ms']['count_pass'] for r in R),ms_rank_pass=sum(r['ms']['rank_gate_pass'] for r in R),
           ms_rank_and_support_pass_at_seed=sum(r['ms']['rank_gate_pass'] and r['ms_plane_fraction']>=.4 for r in R),
           nearest_valid_only_count_pass=sum(r['nearest_valid_only_count']>=80 for r in R),
           nearest_valid_only_support_pass=sum(r['nearest_valid_only_fraction']>=.4 for r in R))
    # Natural IMU gaps are recorded independently, not causal proof.
    imu=np.array(read(arm/'bag-input.json')['/livox/imu']['header_ns'],dtype=np.int64)
    gaps=[dict(start_ns=int(imu[i]),end_ns=int(imu[i+1]),duration_s=float((imu[i+1]-imu[i])/1e9),
       nearest_rank_reject_distance_s=min(abs(r['source_ns']-int(imu[i+1])) for r in rows if r['baseline_reason']=='rank')/1e9)
       for i in np.flatnonzero(np.diff(imu)>100_000_000)]
    R=G['rank'];assert R['count']==531 and R['primary_count_fail']==531 and R['primary_count_pass_but_numerical_fail']==0
    rep=dict(stage='Map-4P-D04-rank-decomposition',map_sha256=sha(path),groups=G,natural_IMU_gaps=gaps,
        same_scan_seed_epoch=True,zero_hessian_test_when_less_than_80=True,near_gate_m=.5,nearest_valid_only_counterfactual_not_measurement=True,
        no_pose_export=True,reference_absent=True,gnss=False,hf_admission=False,formal_accuracy=False,promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',rep)
    with (out/'rows.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    print(json.dumps(rep,indent=2))
def shadow(native,path,prior,out):
    _,old,rr,xyz=load(native,path,prior);m=GuardModels(path);rows=[]
    for a,z in zip(old,rr):
        if a['geometry']['reason']!='rank':continue
        raw=xyz(a,z);S=np.asarray(a['seed_T_map_imu']);T,b=solve_guard(m,raw,S)
        assert T is None and b==a['geometry']
        # Counterfactual only. The original primary rank gate remains closed.
        T,s=estimate(m.model,raw,S)
        sp=split(m.model,raw,S) if T is not None else None
        passed=bool(T is not None and sp['passed'])
        rows.append(dict(source_ns=a['source_ns'],prior_reason=a['reason'],baseline=b,
            candidate_geometry=s,split=sp,shadow_pass=passed))
    assert len(rows)==531
    rep=dict(stage='Map-4P-D04-MS-rank-shadow',map_sha256=sha(path),count=len(rows),candidate_reasons=dict(C.Counter(x['candidate_geometry']['reason'] for x in rows)),
       passed_split_count=sum(x['shadow_pass'] for x in rows),deadline_shadow_count=sum(x['shadow_pass'] and x['prior_reason']=='deadline' for x in rows),
       primary_rank_gate_unchanged=True,no_pose_export=True,reference_absent=True,gnss=False,hf_admission=False,formal_accuracy=False,promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',rep)
    with (out/'rows.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    print(json.dumps(rep,indent=2))
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'diagnose':diagnose,'shadow':shadow}[mode](*map(Path,a))
