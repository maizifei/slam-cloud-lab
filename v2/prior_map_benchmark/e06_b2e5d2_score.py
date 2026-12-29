"""Strict full S1 postseed denominator: conditional on physical scan, not delivered cloud."""
import csv,json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5b_runtime import CATALOG_SHA
from e06_b2e4b_pacing import deadline_counts,target_ns
def main(ds,ev,run,out):
    out.mkdir(parents=True,exist_ok=True);m=read(ev/'manifest.json');rt=read(run/'full-runtime-manifest.json');s=read(run/'full-seed.json');r=read(run/'receipt.json')
    assert sha(ev/'manifest.json')==rt['catalog_sha256']==r['catalog_sha256']==CATALOG_SHA[ds]
    assert r['stage']=='E06-B2-E5-D2-S1' and r['dataset']==ds and r['manifest_sha256']==sha(run/'full-runtime-manifest.json')
    assert r['map_sha256']==rt['map_sha256']==m['map_sha256'] and r['seed_sha256']==sha(run/'full-seed.json')==m['seed_sha256'] and not r['reference_runtime_access']
    for name,k in [('reference.csv','reference_sha256'),('clouds.csv','clouds_sha256')]:assert sha(ev/name)==m[k]
    for name,h in r['evidence_hashes'].items():assert sha(run/name)==h
    seed=r['seed_stamp_ns'];assert seed==s['stamp_ns']
    cloud={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(ev/'clouds.csv')}
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    epochs=sorted(t for t in cloud if t>seed and t in ref);assert len(epochs)==m['postseed_reference_epochs'] and all(valid(x) for x in ref.values())
    ss=rows(run/'cloud-sends.csv');sends={int(x['stamp_ns']):x for x in ss};skips={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(run/'causal-skipped.csv')}
    assert len(sends)==len(ss) and not set(sends)&set(skips) and all(cloud[t]==x for t,x in skips.items())
    assert all(cloud[t]==int(x['bag_ns']) and int(x['sent_mono_ns'])>=int(x['target_mono_ns'])==target_ns(r['schedule_mono_ns'],r['first_bag_ns'],cloud[t],'ONE') for t,x in sends.items())
    if r['complete']:assert set(sends)|set(skips)==set(cloud) and r['causal_skipped']==r['odom_missing']
    plan={x['query_ns']:x for x in map(json.loads,(run/'tf-plan.jsonl').read_text().splitlines())}
    sent_tf={x['query_ns']:x for x in map(json.loads,(run/'tf-sent.jsonl').read_text().splitlines())}
    assert all(t in plan and t in sends and plan[t]['source_age_ns']==x['source_age_ns'] and 0<=x['source_age_ns']<=100000000 and plan[t]['source_stamp_ns']==x['source_stamp_ns']<=t and plan[t]['source_recv_mono_ns']<=plan[t]['source_deadline_mono_ns'] and x['driver_sent_mono_ns']<=int(sends[t]['sent_mono_ns']) for t,x in sent_tf.items())
    if r['complete']:assert set(sent_tf)==set(plan)=={t for t in sends if t>=seed}
    err={};delay={};invalid=duplicate=unmatched=0
    for x in map(json.loads,(run/'poses.jsonl').read_text().splitlines()):
        t=x['stamp_ns'];p=np.asarray(x['pose'])
        if x['seed_ack_phase'] or t<=seed:continue
        if t not in sends or t not in ref:unmatched+=1;continue
        if x['frame']!='map' or not valid(p) or x['recv_mono_ns']<int(sends[t]['sent_mono_ns']):invalid+=1;continue
        if t in err:duplicate+=1;continue
        e=error(p,ref[t]);e['class']='correct' if e['xyz_m']<=.15 and e['angle_deg']<=2 else ('danger' if e['xyz_m']>.30 or e['angle_deg']>5 else 'intermediate')
        err[t]=e;delay[t]=((x['recv_mono_ns']-int(sends[t]['target_mono_ns']))/1e6,(x['recv_mono_ns']-int(sends[t]['sent_mono_ns']))/1e6)
    windows=[dict(**w,metrics=summarize(err,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')]
    q=lambda a:dict(zip(('p50','p95','p99','max'),map(float,np.percentile(a,[50,95,99,100])))) if a else None
    d=dict(stage=r['stage'],dataset=ds,method='S1',complete=r['complete'],metrics=summarize(err,epochs),windows=windows,deadlines_ms=deadline_counts([(err.get(t,{}).get('class','missing'),delay.get(t,(None,None))[0]) for t in epochs]),release_to_output_ms=q([x[0] for x in delay.values()]),send_to_output_ms=q([x[1] for x in delay.values()]),causal_skipped=len(skips),causal_skipped_reference_epochs=len(set(skips)&set(epochs)),invalid=invalid,unmatched=unmatched,duplicate=duplicate,registration_seed_sources=r['registration_seed_sources'],reinit_true_events=r.get('reinit_true_events'),resource_scope='S1 native only, excludes frozen S3 LIO',rss_hwm_kib=r.get('rss_hwm_kib'),cpu_ticks=r.get('cpu_ticks'),map_unchanged=r['map_unchanged'],receipt_sha256=sha(run/'receipt.json'),formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','class','xyz_m','angle_deg','release_to_output_ms','send_to_output_ms','causal_skipped'])
        for t in epochs:
            x=err.get(t,{});w.writerow([t,x.get('class','missing'),x.get('xyz_m'),x.get('angle_deg'),*delay.get(t,(None,None)),t in skips])
    print(ds,d['metrics'])
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
