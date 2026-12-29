"""Independent D04 online score: all postseed reference epochs, no retiming/alignment."""
import csv,json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e4b_pacing import deadline_counts
from e06_b2e4b3_online import CLIP
def main(ev,run,out):
    out.mkdir(parents=True,exist_ok=True)
    m=read(ev/'manifest.json');r=read(run/'replay-receipt.json');full=r['stage']=='E06-B2-E5-E1'
    if full:
        from e06_b2e5b_runtime import CATALOG_SHA
        rt=read(run/'full-runtime-manifest.json')
        assert sha(ev/'manifest.json')==rt['catalog_sha256']==r['catalog_sha256']==CATALOG_SHA['D04'] and rt['sensor_index_sha256']==m['sensor_index_sha256'] and rt['map_sha256']==m['map_sha256'] and rt['seed_sha256']==sha(run/'full-seed.json')==m['seed_sha256'] and not rt['reference_access']
        lock=sha(run/'full-runtime-manifest.json')
    else:lock=CLIP;assert sha(ev/'manifest.json')==CLIP
    assert m['dataset']=='D04'
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    ref={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    assert all(valid(x) for x in ref.values());r=read(run/'replay-receipt.json');interface=read(run/'result.json')
    assert not r['reference_access'] and r['source_manifest_sha256']==lock and r['seed_sha256']==m['seed_sha256'] and r['source_map_sha256']==m['map_sha256']
    method=r['method'];assert method in ('S4','S5')
    assert interface['map_unchanged'] and r['seed_calls']<=1
    if method=='S4':assert interface['input_interface_ready'] and r['constructor_seed_count']==1 and r['seed_calls']==0
    else:assert interface['online_interface_ready']
    seed=r['seed_stamp_ns'];clouds={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(ev/'clouds.csv') if int(x['stamp_ns'])>=seed}
    epochs=sorted(set(ref)&set(clouds)-{seed});assert len(epochs)==(m['postseed_reference_epochs'] if full else 432)
    for f in ('cloud-sends.csv','poses.csv','tf-all.csv' if method=='S4' else 'status.csv'):assert sha(run/f)==r[f+'_sha256']
    sends={int(x['stamp_ns']):x for x in rows(run/'cloud-sends.csv')};assert len(sends)==len(rows(run/'cloud-sends.csv'))
    assert all(t in clouds and int(x['bag_ns'])==clouds[t] and int(x['send_ns'])>=int(x['release_ns']) for t,x in sends.items())
    if r['complete']:assert set(sends)==set(clouds)
    if sends:
        first=next(iter(sends.values()));fb=int(first['bag_ns']);fr=int(first['release_ns'])
        from fractions import Fraction
        rate=Fraction(str(r.get('rate',1.0)))
        for x in sends.values():assert abs(int(x['release_ns'])-fr-((int(x['bag_ns'])-fb)*rate.denominator//rate.numerator))<=1
    ts=np.array(sorted(sends),dtype=np.int64);err={};delays={};unmatched=duplicate=invalid=seedrows=0
    for x in rows(run/'poses.csv'):
        p=np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]);t=int(x['stamp_ns'])
        if not valid(p) or x['frame_id']!='map':invalid+=1;continue
        if not len(ts):unmatched+=1;continue
        i=int(np.searchsorted(ts,t));q=int(ts[min((a for a in (i-1,i) if 0<=a<len(ts)),key=lambda a:abs(int(ts[a])-t))])
        if abs(t-q)>1_000_000 or q not in ref:unmatched+=1;continue
        if q==seed:seedrows+=1;continue
        if q in err:duplicate+=1;continue
        rec=int(x['receive_ns']);send=int(sends[q]['send_ns']);release=int(sends[q]['release_ns'])
        if rec<send:invalid+=1;continue
        e=error(p,ref[q]);e['class']='correct' if e['xyz_m']<=.15 and e['angle_deg']<=2 else ('danger' if e['xyz_m']>.30 or e['angle_deg']>5 else 'intermediate')
        err[q]=e;delays[q]=((rec-release)/1e6,(rec-send)/1e6)
    statuses=rows(run/'status.csv') if method=='S5' else []
    qstats=lambda x:{k:float(v) for k,v in zip(('p50','p95','p99','max'),np.percentile(x,[50,95,99,100]))} if len(x) else None
    assert r['stage'] in ('E06-B2-E4-B3','E06-B2-E4-B4-A','E06-B2-E4-B2-R2','E06-B2-E4-B4-B','E06-B2-E5-E1')
    d=dict(stage=r['stage'],pacing_profile=r.get('pacing_profile','ONE'),rate=r.get('rate',1.0),method=method,dataset='D04',complete=r['complete'],seed_accepted=r.get('seed_accepted'),constructor_seed_count=r.get('constructor_seed_count'),metrics=summarize(err,epochs),
      deadlines_ms=deadline_counts([(err.get(t,{}).get('class','missing'),delays.get(t,(None,None))[0]) for t in epochs]),
      release_to_output_ms=qstats([x[0] for x in delays.values()]),send_to_output_ms=qstats([x[1] for x in delays.values()]),
      sender_lateness_ms=qstats([(int(x['send_ns'])-int(x['release_ns']))/1e6 for x in sends.values()]),
      resources=r.get('resources'),duplicate=duplicate,invalid=invalid,unmatched=unmatched,seedrows=seedrows,status_states=dict(Counter(x['state'] for x in statuses)),
      max_reset_count=max((int(x['reset_count']) for x in statuses),default=0) if method=='S5' else None,receipt_sha256=sha(run/'replay-receipt.json'),interface_sha256=sha(run/'result.json'),
      reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False,qualification='online ROS output callback latency includes DDS; first valid observed pose; no alignment; missing retained; not identical offline algorithm settings')
    if full:
        assert method=='S5' and r['seed_calls']==1
        d['windows']=[dict(**w,metrics=summarize(err,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')]
        d['reset_reasons']=dict(Counter(x['last_reset_reason'] for x in statuses))
        d['first_pose_wait_drops_max']=max((int(x['first_pose_wait_drops']) for x in statuses),default=0)
        # Native status coincident with exact reference epoch only; avoid silently assigning previous state.
        state_at={int(x['stamp_ns']):x['state'] for x in statuses}
        d['pose_class_by_exact_status']=dict(Counter(state_at.get(t,'no_exact_status')+':'+err.get(t,{}).get('class','missing') for t in epochs))
    (out/'result.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','class','xyz_m','angle_deg','release_to_output_ms','send_to_output_ms'])
        for t in epochs:
            z=err.get(t,{});w.writerow([t,z.get('class','missing'),z.get('xyz_m'),z.get('angle_deg'),*delays.get(t,(None,None))])
    print(d['metrics'],flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))


