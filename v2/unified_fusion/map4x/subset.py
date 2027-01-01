"""Causal recorded-map availability ablation; no ground truth and no reserialization."""
import sys,bisect,shutil
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map1c3b2'))
import plan as p
I,L,G,A,M=p.IMU,p.LIO,p.GNSS,p.ANCHOR,p.MAP
POLICIES=('outage','periodic20','hybrid20')
NS=10**9

def select(policy, maps, gnss):
    assert policy in POLICIES
    gt=[int(x['delivery_ns']) for x in gnss]
    assert gt==sorted(set(gt)) and gt
    mt=[int(x['delivery_ns']) for x in maps]
    assert mt==sorted(set(mt)) and all(x['source_ns']<=x['delivery_ns'] for x in maps)
    j=0;last_fix=None;recover=None;last_map=None;selected=[];decisions=[]
    for x,t in zip(maps,mt):
        while j<len(gt) and gt[j]<=t:
            if last_fix is not None and gt[j]-last_fix>=2*NS:recover=gt[j]
            last_fix=gt[j];j+=1
        stale=last_fix is None or t-last_fix>=2*NS
        hold=recover is not None and t-recover<=5*NS
        periodic=last_map is None or t-last_map>=20*NS
        take=(stale or hold) if policy=='outage' else periodic if policy=='periodic20' else (periodic or stale or hold)
        if take:
            selected.append(x);last_map=t
        decisions.append(dict(source_ns=x['source_ns'],delivery_ns=t,latest_delivered_fix_ns=last_fix,recovery_start_ns=recover,stale=stale,recovery_hold=hold,periodic_due=periodic,selected=take))
    assert 0<len(selected)<len(maps)
    assert all(d['latest_delivered_fix_ns'] is None or d['latest_delivered_fix_ns']<=d['delivery_ns'] for d in decisions)
    return selected,decisions

def bundle(policy,tapes):
    s=tapes/'J050';plan=p.read(s/'map-plan.json');old=p.read(s/'input.json');source=p.read(s/'source.json');prep=p.read(tapes/'prepare-report.json')
    raw=list(p.rows(s/'bag'));assert p.fingerprint(raw)==old and p.compact(old)==prep['bags']['J050']
    assert source['map_rows']==plan['map_rows'] and len(source['map_rows'])==152
    assert source['arm']=='J050' and len(source['gnss_rows'])==old[G]['count']==3540
    assert [(p.epoch(b),t) for n,t,b in raw if n==G]==[(x['source_ns'],x['delivery_ns']) for x in source['gnss_rows']]
    assert [(p.epoch(b),t) for n,t,b in raw if n==M]==[(x['source_ns'],x['delivery_ns']) for x in source['map_rows']]
    selected,decisions=select(policy,source['map_rows'],source['gnss_rows'])
    ids={x['source_ns'] for x in selected};new=[r for r in raw if r[0]!=M or p.epoch(r[2]) in ids]
    q=p.fingerprint(new);assert all(q[k]==old[k] for k in old if k!=M)
    assert q[M]['header_ns']==[x['source_ns'] for x in selected] and q[M]['count']==len(selected)
    ga,gb=plan['largest_fixed_gap_ns'];inside=sum(ga<x['source_ns']<gb for x in selected)
    report=dict(stage='Map-4X-recorded-light-map-policy',policy=policy,input_map_count=152,selected_map_count=len(selected),inside_longest_fixed_gap=inside,longest_gap_ns=[ga,gb],selection_clock='map delivery epoch; only GNSS CDR delivery <= decision',gnss_stale_s=2,recovery_hold_s=5,background_period_s=20,shared_nonmap_CDR_exact=True,full_feedback_shadow_still_computed=True,not_map_asset_or_live_compute_reduction=True,query_truth_used=False,promotion=False,decisions=decisions)
    plan.update(clean_map_count=len(selected),map_rows=selected,map_observations_inside_largest_fixed_gap=inside)
    source['map_rows']=selected
    return s,plan,source,new,q,report,prep

def prepare(policy,tapes,out):
    import rosbag2_py as rb
    sys.path.insert(0,str(H.parent/'map4wr1'))
    from tapes import write_exact_bag
    s,plan,source,raw,q,r,prep=bundle(policy,tapes);out.mkdir(parents=True,exist_ok=True)
    d=out/'arm';d.mkdir()
    actual=write_exact_bag(rb,d/'bag',(I,L,G,A,M),raw);assert p.fingerprint(actual)==q
    for k in ('common-input.json','plan.json','lio-roster.json','core.yaml','qos.yaml','adapter.yaml','georef.json'):
        shutil.copyfile(s/k,d/k)
    dsrc=p.read(s/'dense-source.json');dsrc.update(map_fingerprint=p.compact(q)[M],map_count=len(source['map_rows']),inside_longest_fixed_gap=r['inside_longest_fixed_gap'],subset_policy=policy,original_full_map_count=152)
    p.write(d/'dense-source.json',dsrc);p.write(d/'input.json',q);p.write(d/'map-plan.json',plan);p.write(d/'source.json',source)
    p.write(out/'selection-report.json',r);p.write(out/'prepare-report.json',dict(stage='Map-4X-subset',contract_sha256=prep['contract_sha256'],bags={'J050':p.compact(q)},exact_shared_CDR_except_intentional_map_subset=True,formal_accuracy=False,promotion=False))
    print({k:v for k,v in r.items() if k!='decisions'},flush=True)

if __name__=='__main__':
    policy,mode,*args=sys.argv[1:]
    if mode=='plan':
        *_,r,_=bundle(policy,Path(args[0]));print({k:v for k,v in r.items() if k!='decisions'})
    elif mode=='prepare':prepare(policy,*map(Path,args))
    else:raise ValueError(mode)
