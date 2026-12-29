"""Evaluator-only decomposition of causal LIO vs matched native scan-to-map and status gates.
Fixed one-seed SE(3), never trajectory alignment; exploratory gate counterfactual only.
"""
import csv,json,sys,math
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5b_runtime import CATALOG_SHA
def cls(e):return 'correct' if e['xyz_m']<=.15 and e['angle_deg']<=2 else ('danger' if e['xyz_m']>.30 or e['angle_deg']>5 else 'intermediate')
def align(seed,old,new):
    A,B,C=[Rotation.from_quat(v[3:]) for v in (seed,old,new)]
    return np.array([*(seed[:3]+A.apply(B.inv().apply(new[:3]-old[:3]))),*(A*B.inv()*C).as_quat()])
def load(ds,ev,run,score):
    m=read(ev/'manifest.json');r=read(run/'receipt.json');sc=read(score/'result.json');s=read(run/'full-seed.json')
    assert sha(ev/'manifest.json')==r['catalog_sha256']==CATALOG_SHA[ds] and r['complete'] and sc['receipt_sha256']==sha(run/'receipt.json')
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256'] and sha(run/'full-seed.json')==m['seed_sha256']
    for f,h in r['evidence_hashes'].items():assert sha(run/f)==h
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    labels={int(x['stamp_ns']):x for x in rows(score/'per-epoch.csv')}
    epochs=sorted(labels);assert len(epochs)==m['postseed_reference_epochs']
    sends={int(x['stamp_ns']):x for x in rows(run/'cloud-sends.csv')}
    status={x['stamp_ns']:x['status'][0]['values'] for x in map(json.loads,(run/'status.jsonl').read_text().splitlines())}
    plan={x['query_ns']:x for x in map(json.loads,(run/'tf-plan.jsonl').read_text().splitlines())}
    poses={}
    for x in map(json.loads,(run/'poses.jsonl').read_text().splitlines()):
        t=x['stamp_ns'];p=np.asarray(x['pose'])
        if t in labels and t in sends and not x['seed_ack_phase'] and x['frame']=='map' and valid(p) and x['recv_mono_ns']>=int(sends[t]['sent_mono_ns']):
            poses.setdefault(t,p)
    assert len(poses)==sc['metrics']['matched'] and Counter(x['class'] for x in labels.values())['danger']==sc['metrics']['danger']
    seed=np.array(s['pose_xyzw']);old=np.asarray(plan[s['stamp_ns']]['pose'])
    pred={t:align(seed,old,np.asarray(plan[t]['pose'])) for t in epochs if t in plan}
    return m,ref,labels,epochs,poses,pred,status
def main(ds,ev,run,score,out):
    out.mkdir(parents=True,exist_ok=True)
    m,ref,labels,epochs,poses,pred,status=load(ds,ev,run,score)
    lio={t:error(p,ref[t]) for t,p in pred.items()};native={t:error(p,ref[t]) for t,p in poses.items()}
    for d in (lio,native):
        for e in d.values():e['class']=cls(e)
    for t,e in native.items():assert e['class']==labels[t]['class']
    paired=sorted(set(lio)&set(native));gates={};conf=Counter(); records=[]
    def value(z,k):
        try:v=float(z.get(k,'nan'));return v if math.isfinite(v) else None
        except ValueError:return None
    for t in epochs:
        z=status.get(t,{});c=labels[t]['class'];lc=lio.get(t,{}).get('class','missing');conf[(lc,c)]+=1
        records.append(dict(stamp_ns=t,native_class=c,lio_class=lc,native_pos_m=native.get(t,{}).get('xyz_m'),lio_pos_m=lio.get(t,{}).get('xyz_m'),lio_deg=lio.get(t,{}).get('angle_deg'),native_deg=native.get(t,{}).get('angle_deg'),failure_category=z.get('failure_category'),recovery_action=z.get('recovery_action'),inlier=value(z,'inlier_ratio'),fitness=value(z,'fitness_score'),correction_m=value(z,'correction_translation_m'),correction_deg=value(z,'correction_yaw_deg')))
    for i in (.45,.60,.75,.90):
        for d in (.1,.25,.5,1.0):
            key=f'inlier>={i}_correction<={d}'
            keep={x['stamp_ns']:native[x['stamp_ns']] for x in records if x['stamp_ns'] in native and x['inlier'] is not None and x['correction_m'] is not None and x['inlier']>=i and x['correction_m']<=d}
            gates[key]=summarize(keep,epochs)
    windows=[]
    for w in read(ev/'windows.json'):
        ep=[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']]
        windows.append(dict(**w,lio=summarize(lio,ep),native=summarize(native,ep)))
    result=dict(stage='E06-B2-E5-F1',dataset=ds,metrics_native=summarize(native,epochs),metrics_seed_anchored_lio=summarize(lio,epochs),paired_native=summarize(native,paired),paired_lio=summarize(lio,paired),windows=windows,
        class_confusion={a+':'+b:n for (a,b),n in conf.items()},status_action_class=dict(Counter(str(x['recovery_action'])+':'+x['native_class'] for x in records)),
        gate_grid=gates,receipt_sha256=sha(run/'receipt.json'),score_sha256=sha(score/'result.json'),formal_accuracy=False,promotion=False,rank_allowed=False,
        qualification='single seed-aligned causal LIO ZOH, no trajectory fitting; correspondence score grid posthoc filtering, not closed-loop changes; cannot select production thresholds from these two datasets')
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'diagnostic.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    print(ds,result['metrics_seed_anchored_lio'],result['class_confusion'])
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
