"""Reference-free candidate sensitivity on the full 562-scan roster; no HF."""
import collections as C,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from guard import g,GuardModels,solve_guard,delta,split,POLICY
POLICIES=(POLICY,)
solve=solve_guard
from geometry import load
def summarize(rows):
    z={}
    for policy in POLICIES:
        r=[x for x in rows if x['policy']==policy]
        nominal=[x for x in r if x['nominal_reason']=='accepted']
        small=[v for x in nominal for v in x['small']]
        good=[v for v in small if v['reason']=='accepted']
        unsafe=[v for v in good if v['delta']['position_m']>.10 or v['delta']['rotation_deg']>2]
        gross=[x['wrong_seed'] for x in r if 'wrong_seed' in x]
        new=[x for x in nominal if x['baseline_reason']!='accepted']
        z[policy]=dict(n=len(r),nominal_accepted=len(nominal),nominal_reasons=dict(C.Counter(x['nominal_reason'] for x in r)),
            newly_accepted=len(new),newly_accepted_split_pass=sum(x['independent_split']['passed'] for x in new),
            baseline_rank_newly_accepted=sum(x['baseline_reason']=='rank' for x in new),
            baseline_rank_newly_accepted_split_pass=sum(x['baseline_reason']=='rank' and x['independent_split']['passed'] for x in new),
            small_probe_attempts=len(small),small_probe_accepted=len(good),accepted_delta_over_10cm_or_2deg=len(unsafe),
            both_small_accepted_consistent=sum(all(v['reason']=='accepted' and v['delta']['position_m']<=.10 and v['delta']['rotation_deg']<=2 for v in x['small']) for x in nominal),
            wrong_seed_probes=len(gross),wrong_seed_accepted=sum(v['reason']=='accepted' for v in gross),
            wrong_seed_accepted_without_nominal=sum(v['reason']=='accepted' and 'delta' not in v for v in gross),
            wrong_seed_far_from_nominal=sum(v.get('delta',{}).get('position_m',0)>.5 or v.get('delta',{}).get('rotation_deg',0)>10 for v in gross),
            nominal_rejections_recovered_by_small_probe=sum(x['nominal_reason']!='accepted' and any(v['reason']=='accepted' for v in x['small']) for x in r),
            nominal_compute_ms_p95=float(np.quantile([x['compute_ms'] for x in r],.95)))
    return z
def run(root,arm,out,shard):
    query,roster,live,_=load(root,arm);g.selftest();rows=[]
    m={k:GuardModels(root/'full/map.pcd') for k in POLICIES}
    # Gross empty-overlap negative: no candidate may emit.
    j=roster[0];x=g.scan(query/'scans'/j['scan']);seed=np.array(live[0]['seed_T_map_imu']);far=seed.copy();far[:3,3]+=10000
    assert all(solve(v,x,far)[0] is None for v in m.values())
    for i in range(shard*281,(shard+1)*281):
        j=roster[i];old=live[i];f=query/'scans'/j['scan'];g.ck(f,j['scan_sha256']);x=g.scan(f);seed=np.array(old['seed_T_map_imu'])
        for k,v in m.items():
            start=time.monotonic();T,s=solve(v,x,seed);time_ms=(time.monotonic()-start)*1000
            r=dict(index=i,source_ns=int(j['source_ns']),policy=k,baseline_reason=old['geometry']['reason'],
                nominal_reason=s['reason'],compute_ms=time_ms,small=[])
            if T is not None:
                r['pose']=T.tolist()
                if old['geometry']['reason']!='accepted':
                    r['independent_split']=s['split'] if k==POLICY else split(v.model,x,seed)
            for sign in (-1,1):
                Z=seed.copy();Z[:3,3]+=sign*.15*seed[:3,0]
                Z[:3,:3]=Rotation.from_euler('z',sign*3,degrees=True).as_matrix()@seed[:3,:3]
                W,w=solve(v,x,Z);trial=dict(sign=sign,reason=w['reason'])
                if T is not None and W is not None:trial['delta']=delta(T,W)
                if W is not None:trial['pose']=W.tolist()
                r['small'].append(trial)
            # Deterministic local-wrong-seed challenge every 18th source scan.
            # A returned pose far from nominal is a consistency warning, not
            # ground-truth error; this tracker is not a global relocalizer.
            if i%18==0:
                Z=seed.copy();Z[:3,3]+=5*seed[:3,0]
                W,w=solve(v,x,Z);r['wrong_seed']=dict(reason=w['reason'])
                if T is not None and W is not None:r['wrong_seed']['delta']=delta(T,W)
            rows.append(r)
    out.mkdir(parents=True,exist_ok=True);g.write(out/'rows.json',rows)
    g.write(out/'report.json',dict(stage='Map-2-C2-R1-guard-stress',shard=shard,summary=summarize(rows),query_truth_read=False,emitted_factors=0,promotion=False))
    print(json.dumps(summarize(rows),indent=2),flush=True)
def merge(root,out):
    rows=[]
    for i in (0,1):
        v=g.read(root/str(i)/'report.json');a=g.read(root/str(i)/'rows.json')
        assert v['shard']==i and v['summary']==summarize(a) and not v['query_truth_read'];rows+=a
    assert sorted((r['index'],r['policy']) for r in rows)==sorted((i,p) for i in range(562) for p in POLICIES)
    out.mkdir(parents=True,exist_ok=True);g.write(out/'report.json',dict(stage='Map-2-C2-R1-guard-stress-full',summary=summarize(rows),query_truth_read=False,emitted_factors=0,promotion=False))
    g.write(out/'rows.json',rows);print(json.dumps(summarize(rows),indent=2))
if __name__=='__main__':
    if sys.argv[1]=='merge':merge(*map(Path,sys.argv[2:]))
    else:run(*map(Path,sys.argv[2:5]),int(sys.argv[5]))
