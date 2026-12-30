"""Independent native run traces; agreement counterfactual, NOT simultaneous runtime.
Each matched candidate must satisfy its own <=200ms release-to-output deadline.
No evaluation reference used for decisions. Map pose output is S1 only, never averaged.
"""
import bisect,json,sys
from pathlib import Path
import numpy as np
from collections import Counter
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5f1_diagnose import load,cls
from e06_b2e5g1_state import simulate,DEADLINE
from e06_b2e5b_runtime import CATALOG_SHA

def other(run,seed):
    r=read(run/'replay-receipt.json');rt=read(run/'full-runtime-manifest.json')
    assert r['seed_stamp_ns']==seed and r['catalog_sha256']==CATALOG_SHA['D04'] and r['source_manifest_sha256']==sha(run/'full-runtime-manifest.json')
    assert r['seed_sha256']==rt['seed_sha256']==sha(run/'full-seed.json') and r['source_map_sha256']==rt['map_sha256'] and not r['reference_access'] and read(run/'result.json')['map_unchanged']
    for f in ('cloud-sends.csv','poses.csv','tf-all.csv' if r['method']=='S4' else 'status.csv'):
        assert sha(run/f)==r[f+'_sha256']
    sends={int(x['stamp_ns']):x for x in rows(run/'cloud-sends.csv')};ts=sorted(sends);out={}
    for x in rows(run/'poses.csv'):
        p=np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]);t=int(x['stamp_ns'])
        if not valid(p) or x['frame_id']!='map' or not ts:continue
        i=bisect.bisect_left(ts,t);q=min((ts[a] for a in (i-1,i) if 0<=a<len(ts)),key=lambda a:abs(a-t))
        rec=int(x['receive_ns']);send=int(sends[q]['send_ns']);release=int(sends[q]['release_ns'])
        if q>seed and abs(q-t)<=1_000_000 and send<=rec<=release+DEADLINE:
            out.setdefault(q,dict(pose=p.tolist(),native_stamp_ns=t,delay_ms=(rec-release)/1e6))
    return out

def main(ev,s1,score,s4,s5,s5r,out):
    out.mkdir(parents=True,exist_ok=True);seed=read(s1/'full-seed.json')['stamp_ns']
    inputs={k:other(p,seed) for k,p in [('S4',s4),('S5_BASE',s5),('S5_DELTA',s5r)]}
    rec=[]
    for x in simulate('D04',s1):
        if x['profile']!='EVERY_TIMELY' or x['decision']!='MAP_UPDATE':continue
        t=x['stamp_ns'];p=np.array(x['pose']);v=dict(stamp_ns=t,pose=x['pose'],s1_receive_ns=x['measurement_recv_ns'],s1_deadline_ns=x['deadline_ns'])
        for k,source in inputs.items():
            z=source.get(t)
            if z is None:v[k]=None;continue
            e=error(p,np.array(z['pose']));v[k]=dict(**z,translation_m=e['xyz_m'],angle_deg=e['angle_deg'])
        rec.append(v)
    trace=out/'decisions.jsonl';trace.write_text(''.join(json.dumps(x,allow_nan=False)+'\n' for x in rec))
    m,ref,labels,epochs,poses,pred,status=load('D04',ev,s1,score);errors={v['stamp_ns']:error(np.array(v['pose']),ref[v['stamp_ns']]) for v in rec if v['stamp_ns'] in ref and v['stamp_ns'] in labels}
    for t,x in errors.items():x['class']=cls(x);assert x['class']==labels[t]['class']
    metrics={'S1_TIMELY':summarize(errors,epochs)};coverage={}
    for dm,dg in ((.15,2.),(.30,5.)):
        def agree(v,k):return v[k] is not None and v[k]['translation_m']<=dm and v[k]['angle_deg']<=dg
        for k in inputs:
            key=f'{k}_{dm}_{dg}';keep={v['stamp_ns']:errors[v['stamp_ns']] for v in rec if v['stamp_ns'] in errors and agree(v,k)}
            metrics[key]=summarize(keep,epochs);coverage[key]=sum(v['stamp_ns'] in errors and v[k] is not None for v in rec)
        key=f'EITHER_S4_S5_DELTA_{dm}_{dg}'
        metrics[key]=summarize({v['stamp_ns']:errors[v['stamp_ns']] for v in rec if v['stamp_ns'] in errors and (agree(v,'S4') or agree(v,'S5_DELTA'))},epochs)
        key=f'BOTH_S4_S5_DELTA_{dm}_{dg}'
        metrics[key]=summarize({v['stamp_ns']:errors[v['stamp_ns']] for v in rec if v['stamp_ns'] in errors and agree(v,'S4') and agree(v,'S5_DELTA')},epochs)
    result=dict(stage='E06-B2-E5-G2',dataset='D04',deadline_ms=200,metrics=metrics,common_available=coverage,decision_sha256=sha(trace),receipts={k:sha(p/'replay-receipt.json') for k,p in [('S4',s4),('S5_BASE',s5),('S5_DELTA',s5r)]},s1_receipt_sha256=sha(s1/'receipt.json'),qualification='separate native runs on identical original query epochs, each own timing origin; no simultaneous execution, compute budget, feedback, voting pose or correctness guarantee; fixed 1ms S4/S5 association and two fixed agreement envelopes; no production selection',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print({k:(x['correct'],x['danger'],x['matched']) for k,x in metrics.items()})
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
