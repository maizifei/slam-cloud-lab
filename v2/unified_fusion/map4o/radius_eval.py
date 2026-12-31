"""Paired, nonadmitting geometry screen. No candidate pose is exported."""
import collections as C,sys,time
from pathlib import Path
import numpy as np
from normal_model import load,solve_extra,solve_guard,read,write,sha,PAIRS,U
sys.path.insert(0,str(U/'map4l'))
from seed_geometry import Evaluator
import json
def lines(p):return [json.loads(x) for x in p.open()]
def compare(m,V,x,S,old,old_T=None):
    T,b=solve_guard(m,x,S)
    assert b['reason']==old, (old,b['reason'])
    assert (T is not None)==(old=='accepted')
    if old_T is not None:
        assert T is not None and np.max(abs(T-np.asarray(old_T)))<1e-5
    z={}
    for k,model in V.items():
        start=time.monotonic();P,s=solve_extra(model,x,S,(T,b));ms=(time.monotonic()-start)*1e3
        if T is not None:
            assert P is not None and np.array_equal(T,P)
        if old!='support':
            assert s['reason']==old and not s['extra_attempted']
        else:
            assert s['extra_attempted']
            if P is not None:assert s['split']['passed'] and s['reason']=='accepted'
        assert (P is not None)==(s['reason']=='accepted')
        z[k]=dict(reason=s['reason'],extra_attempted=s['extra_attempted'],extra_ms=ms,geometry=s)
    return z
def metrics(rows,k,edges=None):
    a=[r['baseline_reason'] for r in rows];b=[r['candidates'][k]['reason'] for r in rows]
    added=[r for r in rows if r['baseline_reason']!='accepted' and r['candidates'][k]['reason']=='accepted']
    retained=sum(p==q=='accepted' for p,q in zip(a,b));base=a.count('accepted');new=b.count('accepted')
    assert retained==base and new==base+len(added)
    times=[r['candidates'][k]['extra_ms'] for r in rows if r['candidates'][k]['extra_attempted']]
    z=dict(count=len(rows),baseline_accepted=base,candidate_accepted=new,retained=retained,lost=0,added=len(added),
        extra_attempted=len(times),extra_p95_ms=float(np.percentile(times,95)) if times else None,
        dispositions=dict(C.Counter(b)),transitions=dict(C.Counter(p+'->'+q for p,q in zip(a,b))),
        deadline_added=sum(r.get('prior_reason')=='deadline' for r in added))
    if edges:
        def gap(rs):return float(max(np.diff([edges[0],*rs,edges[1]]))/1e9)
        z.update(baseline_geometric_outage_s=gap([r['source_ns'] for r in rows if r['baseline_reason']=='accepted']),
          candidate_geometric_outage_s=gap([r['source_ns'] for r in rows if r['candidates'][k]['reason']=='accepted']))
    return z
def finish(out,rows,r):
    out.mkdir(parents=True,exist_ok=True)
    with (out/'matching.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    r.update(no_pose_export=True,hf_admission=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',r);print(json.dumps(r,indent=2))
def oracle(native,hinput,asset,reference,old,model,out):
    ev=Evaluator(native,hinput,asset,reference);m,V=load(asset/'map.pcd',model);rr=lines(old/'oracle-diagnostics.jsonl')
    assert len(rr)==168;rows=[]
    for a in rr:
        r=ev.at(a['target_elapsed_s']);z=ev.hypotheses(r);assert r['stamp_ns']==a['source_ns']
        S=np.array(next(x['T_local_map_imu'] for x in z['hypotheses'] if x['frame']==a['frame']))
        b=a['geometry']['reason'];c=compare(m,V,ev.cloud(r),S,b)
        rows.append(dict(source_ns=a['source_ns'],target_elapsed_s=a['target_elapsed_s'],frame=a['frame'],baseline_reason=b,candidates=c))
    G={k:{name:metrics([r for r in rows if r['frame']==name],k) for name in ('reference_as_imu','reference_as_lidar')} for k in PAIRS}
    assert all([z['count'],z['baseline_accepted']]==[84,b] for g in G.values() for z,b in zip(g.values(),[33,31]))
    finish(out,rows,dict(stage='Map-4O-oracle',dataset='D07',groups=G,map_sha256=sha(asset/'map.pcd'),
        same_scan_and_seed=True,reference_only_in_isolated_oracle=True))
EXPECTED={'warmup':(727,192),'ack':(727,275),'hf':(727,279),'D03':(75,21),'D04':(676,103)}
def causal(label,native,path,prior,model,out,limit=None):
    arm=prior/'arm';ap=read(arm/'anchor-plan.json');assert ap['map_sha256']==sha(path)
    old=lines(arm/'run/producer.jsonl');rr=read(arm/'roster.json')
    assert len(old)==len(rr)==EXPECTED[label][0] and sum(x['geometry']['reason']=='accepted' for x in old)==EXPECTED[label][1]
    assert [x['source_ns'] for x in old]==[x['source_ns'] for x in rr]==sorted(set(x['source_ns'] for x in rr))
    native_rows=read(native/'native-body-roster.json');lookup={}
    for r in native_rows:
        if 'native_body_sha256' in r:
            k=(r['stamp_ns'],r['native_body_sha256']);assert k not in lookup;lookup[k]=r
    m,V=load(path,model);rows=[]
    for x,z in list(zip(old,rr))[:limit]:
        t=x['source_ns'];assert x['seed_lio_ns']==t and x['source_scan_sha256']==z['scan_sha256']
        r=lookup[t,z['scan_sha256']];p=native/'native_trace'/f"body-{r['index']}.xyz";assert sha(p)==r['native_body_sha256']==z['scan_sha256']
        xyz=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(xyz)==r['points']==z['point_count']
        b=x['geometry']['reason'];c=compare(m,V,xyz,np.asarray(x['seed_T_map_imu']),b,x.get('T_map_imu') if x['reason']=='published' else None)
        rows.append(dict(source_ns=t,baseline_reason=b,prior_reason=x['reason'],candidates=c))
    if limit is not None:
        print({k:metrics(rows,k) for k in PAIRS});return
    edges=[ap['bootstrap_ns'],read(arm/'bag-input.json')['/livox/imu']['header_ns'][-1]]
    assert edges[0]<rows[0]['source_ns']<=rows[-1]['source_ns']<edges[1]
    finish(out,rows,dict(stage='Map-4O-causal',history=label,map_sha256=sha(path),groups={k:metrics(rows,k,edges) for k in PAIRS},
        same_scan_and_seed=True,reference_absent=True,closed_loop_not_tested=True,original_published_count=sum(x['reason']=='published' for x in old)))
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='oracle':oracle(*map(Path,a))
    elif mode=='causal':causal(a[0],*map(Path,a[1:]))
    elif mode=='probe':causal(a[0],*map(Path,a[1:-1]),limit=int(a[-1]))
    else:raise ValueError(mode)
