"""Frozen-source causal global correction state replay; not live S1, not HF.
All decisions run over original sensor queries (including those without reference).
Evaluation reads truth only after serializing all decisions.
"""
import csv,json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from e06_b2e5f1_diagnose import align,load,cls
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5b_runtime import CATALOG_SHA
DEADLINE=200_000_000
# Fixed engineering hypotheses. No threshold selection on this data.
PROFILES={'SEED_ONLY':None,'EVERY_TIMELY':(float('inf'),float('inf')),'BOUNDED':(.30,6.),'BOUNDED_TIGHT':(.15,3.)}
STALE=2_000_000_000

def simulate(ds,run):
    r=read(run/'receipt.json');s=read(run/'full-seed.json');seed=s['stamp_ns']
    assert r['catalog_sha256']==CATALOG_SHA[ds] and r['complete'] and not r['reference_runtime_access']
    for f,h in r['evidence_hashes'].items():assert sha(run/f)==h
    assert sha(run/'full-seed.json')==r['seed_sha256']
    plan={x['query_ns']:x for x in map(json.loads,(run/'tf-plan.jsonl').read_text().splitlines())}
    for t,v in plan.items():
        assert 0<=t-v['source_stamp_ns']==v['source_age_ns']<=100_000_000 and v['source_recv_mono_ns']<=v['source_deadline_mono_ns'] and valid(v['pose'])
    sends={int(x['stamp_ns']):x for x in rows(run/'cloud-sends.csv')}
    poses={}
    for x in map(json.loads,(run/'poses.jsonl').read_text().splitlines()):
        t=x['stamp_ns'];p=x['pose']
        if t<=seed or t not in sends or t not in plan or x['seed_ack_phase'] or x['frame']!='map' or p is None or not valid(p):continue
        send=int(sends[t]['sent_mono_ns']);target=int(sends[t]['target_mono_ns'])
        if send<=x['recv_mono_ns']<=target+DEADLINE:poses.setdefault(t,x)
    states={k:(seed,np.array(s['pose_xyzw']),np.array(plan[seed]['pose'])) for k in PROFILES};records=[]
    # Original sends plus plan-missing cloud queries come from frozen skipped-cloud evidence if available.
    # No synthetic pose at missing-input epochs. No retroactive updates.
    last_deadline=-1
    skipped={int(x['stamp_ns']) for x in rows(run/'causal-skipped.csv')}
    assert not skipped&set(plan) and len(skipped)==r['causal_skipped']
    for t in sorted(set(sends)|set(plan)|skipped):
        if t<=seed:continue
        if t not in plan:
            for key in PROFILES:records.append(dict(stamp_ns=t,profile=key,decision='NO_CAUSAL_LIO',pose=None,anchor_ns=states[key][0],anchor_age_s=(t-states[key][0])/1e9))
            continue
        assert t in sends and plan[t]['bag_ns']==int(sends[t]['bag_ns'])
        now=int(sends[t]['target_mono_ns'])+DEADLINE;assert now>=last_deadline;last_deadline=now
        q=np.array(plan[t]['pose']);obs=poses.get(t)
        for key,thr in PROFILES.items():
            a,p,old=states[key];pred=align(p,old,q);decision='PROPAGATE';d=deg=None
            if obs is not None and thr is not None:
                diff=error(np.array(obs['pose']),pred);d=diff['xyz_m'];deg=diff['angle_deg']
                if d<=thr[0] and deg<=thr[1]:
                    pred=np.array(obs['pose']);states[key]=(t,pred,q);a=t;decision='MAP_UPDATE'
                else:decision='REJECT_INNOVATION'
            records.append(dict(stamp_ns=t,profile=key,decision=decision,deadline_ns=now,measurement_recv_ns=obs['recv_mono_ns'] if obs else None,innovation_m=d,innovation_deg=deg,pose=pred.tolist(),anchor_ns=a,anchor_age_s=(t-a)/1e9,quality='FRESH_ANCHOR' if t-a<=STALE else 'STALE_ANCHOR'))
    return records

def main(ds,ev,run,score,out):
    out.mkdir(parents=True,exist_ok=True);records=simulate(ds,run)
    trace=out/'trace.jsonl';trace.write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in records))
    m,ref,labels,epochs,poses,pred,status=load(ds,ev,run,score)
    metrics={}
    for key in PROFILES:
        rs=[v for v in records if v['profile']==key];by={v['stamp_ns']:v for v in rs};err={t:error(np.array(by[t]['pose']),ref[t]) for t in epochs if t in by and by[t]['pose'] is not None}
        for x in err.values():x['class']=cls(x)
        fresh={t:x for t,x in err.items() if by[t]['quality']=='FRESH_ANCHOR'}
        updates={t:x for t,x in err.items() if by[t]['decision']=='MAP_UPDATE'}
        metrics[key]=dict(all_propagated=summarize(err,epochs),fresh_only=summarize(fresh,epochs),accepted_updates=summarize(updates,epochs),decision_counts=dict(Counter(v['decision'] for v in rs)),longest_anchor_age_s=max(v['anchor_age_s'] for v in rs),windows=[dict(**w,metrics=summarize(err,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')])
    result=dict(stage='E06-B2-E5-G1',dataset=ds,deadline_ms=200,fresh_anchor_limit_s=2,profiles=list(PROFILES),metrics=metrics,trace_sha256=sha(trace),native_receipt_sha256=sha(run/'receipt.json'),score_sha256=sha(score/'result.json'),qualification='stateful frozen-stream counterfactual, not live closed-loop S1 or HF; update anchors from same epoch only within 200ms; seed only; propagated estimate not a trusted estimate; stale never considered fresh; missing causal query not filled; no future/retrospective update',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(ds,{k:{'all':(v['all_propagated']['correct'],v['all_propagated']['danger']),'fresh':(v['fresh_only']['correct'],v['fresh_only']['danger'])} for k,v in metrics.items()})
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
