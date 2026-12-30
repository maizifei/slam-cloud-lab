"""Causal shadow monitor: relative SE(3) consistency, no reference in decisions.
Native poses are unchanged; evaluation labels only used after decision records are frozen.
"""
import bisect,csv,json,math,sys
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2e5f1_diagnose import load,cls
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
# Fixed engineering hypotheses, not selected from either evaluation sequence.
PROFILES={
 'SHORT':[(500_000_000,.15,3.)],
 'MULTI':[(500_000_000,.15,3.),(1_500_000_000,.30,6.)],
 'MULTI_LOOSE':[(500_000_000,.30,6.),(1_500_000_000,.60,12.)]}
MAX_AGE=300_000_000
def rel(a,b):
    A=Rotation.from_quat(a[3:]);B=Rotation.from_quat(b[3:])
    return A.inv().apply(b[:3]-a[:3]),A.inv()*B
def residual(a,b,c,d):
    x,r=rel(a,b);y,s=rel(c,d)
    return float(np.linalg.norm(x-y)),float(np.degrees((r.inv()*s).magnitude()))
def decisions(run,seed):
    raw=read(run/'receipt.json')
    plan={v['query_ns']:np.array(v['pose']) for v in map(json.loads,(run/'tf-plan.jsonl').read_text().splitlines())}
    sends={int(x['stamp_ns']):x for x in rows(run/'cloud-sends.csv')}
    # Native callback receipt times. A current decision cannot read a later pose even when header time is earlier.
    current={}
    for v in map(json.loads,(run/'poses.jsonl').read_text().splitlines()):
        t=v['stamp_ns'];p=np.array(v['pose'])
        if t>seed and t in plan and t in sends and v['frame']=='map' and not v['seed_ack_phase'] and valid(p) and v['recv_mono_ns']>=int(sends[t]['sent_mono_ns']):
            current.setdefault(t,(v['recv_mono_ns'],p))
    ts=sorted(current);records=[]
    for t in ts:
        now,p=current[t];rec=dict(stamp_ns=t,receive_ns=now)
        for h in sorted({v[0] for p in PROFILES.values() for v in p}):
            i=bisect.bisect_right(ts,t-h)-1;key=str(h)
            while i>=0 and ts[i]>=t-h-MAX_AGE and current[ts[i]][0]>now:i-=1
            if i<0 or ts[i]<t-h-MAX_AGE:
                rec[key+'_anchor']=None;rec[key+'_translation_m']=None;rec[key+'_angle_deg']=None;continue
            a=ts[i];d,deg=residual(current[a][1],p,plan[a],plan[t])
            rec[key+'_anchor']=a;rec[key+'_translation_m']=d;rec[key+'_angle_deg']=deg
            assert current[a][0]<=now and t-a>=h
        for name,checks in PROFILES.items():
            rec[name]=all(rec[str(h)+'_translation_m'] is not None and rec[str(h)+'_translation_m']<=dm and rec[str(h)+'_angle_deg']<=dg for h,dm,dg in checks)
        records.append(rec)
    return records
def main(ds,ev,run,score,out):
    out.mkdir(parents=True,exist_ok=True);seed=read(run/'full-seed.json')['stamp_ns']
    # Freeze unlabeled decision trace BEFORE evaluator access.
    records=decisions(run,seed)
    trace=out/'decisions.csv'
    with trace.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    m,ref,labels,epochs,poses,pred,status=load(ds,ev,run,score)
    native={t:error(p,ref[t]) for t,p in poses.items()}
    for t,v in native.items():v['class']=cls(v);assert v['class']==labels[t]['class']
    by={r['stamp_ns']:r for r in records};assert set(native)<=set(by)
    metrics={}
    for key in ('NATIVE',*PROFILES):
        kept={t:v for t,v in native.items() if key=='NATIVE' or by[t][key]}
        metrics[key]=summarize(kept,epochs)
        metrics[key]['rejected_native_correct']=sum(v['class']=='correct' and t not in kept for t,v in native.items())
        metrics[key]['rejected_native_danger']=sum(v['class']=='danger' and t not in kept for t,v in native.items())
    d=dict(stage='E06-B2-E5-F3',dataset=ds,profiles=PROFILES,lookback_tolerance_ns=MAX_AGE,metrics=metrics,decision_count=len(records),decision_sha256=sha(trace),source_receipt_sha256=sha(run/'receipt.json'),score_sha256=sha(score/'result.json'),
      qualification='no state feedback or synthetic poses, relative native vs causal LIO displacement over fixed horizons; past native poses can themselves be wrong, not an absolute integrity proof; no production thresholds chosen',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    print(ds,{k:(v['correct'],v['danger'],v['matched']) for k,v in metrics.items()},flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
