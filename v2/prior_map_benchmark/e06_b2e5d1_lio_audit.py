"""Causal-only audit of frozen full LIO outputs vs original S1 scan schedule; no truth."""
import bisect,csv,json,math,sys
from pathlib import Path
import numpy as np
from e06_b2e5b_runtime import load_catalog,sha,read,write,CATALOG_SHA
def main(ds,cat,run,out):
    out.mkdir(parents=True,exist_ok=True);m,index=load_catalog(ds,cat);seed=read(cat/'seed.json')
    source=read(run/'full-lio-source-manifest.json');r=read(run/'receipt.json')
    assert source['catalog_sha256']==CATALOG_SHA[ds] and source['sensor_index_sha256']==m['sensor_index_sha256']
    assert not any(source[k] for k in ('map_access','seed_access','reference_access'))
    assert sha(run/'full-lio-source-manifest.json')==r['manifest_sha256'] and r['tape_sha256']==source['tape_sha256']
    assert not any(r[k] for k in ('map_access','seed_access','reference_access'))
    original=[(x[5],x[1]) for x in index if x[4]=='/livox/lidar']
    with (run/'cloud-sends.csv').open() as f:
        sent=[(int(x['stamp_ns']),int(x['bag_ns']),int(x['sent_mono_ns']),int(x['target_mono_ns'])) for x in csv.DictReader(f)]
    assert [(x[0],x[1]) for x in sent]==original[:len(sent)]
    if r['complete']:assert len(sent)==len(original) and r['counts']==source['counts']
    def load(name):
        with (run/name).open() as f:return [json.loads(x) for x in f if x.strip()]
    high=load('imu-odom.jsonl');low=load('lio-odom.jsonl')
    def allowed(x):
        v=x['pose'];return x['frame']=='world' and x['stamp_ns']>0 and v is not None and len(v)==7 and all(math.isfinite(a) for a in v) and abs(sum(a*a for a in v[3:])-1)<.02
    good=sorted([(x['recv_mono_ns'],x['stamp_ns']) for x in high if allowed(x)])
    first=r.get('first_bag_ns');sched=r.get('schedule_mono_ns')
    # Same source relative bag-arrival wall schedule; no later availability, no future source pose.
    q=[(x[5],x[1]) for x in index if x[4]==m['s1_cloud_topic'] and x[5]>seed['stamp_ns']]
    assert len(q)==m['postseed_scans']
    avail=[];j=0;rr=[];ages=[]
    for t,b in q:
        rel=sched+b-first if sched is not None and first is not None else -1
        while j<len(good) and good[j][0]<=rel:
            recv,stamp=good[j];bisect.insort(avail,(stamp,recv));j+=1
        i=bisect.bisect_right(avail,(t,2**63-1))-1
        if i>=0 and 0<=t-avail[i][0]<=100_000_000:
            st,received=avail[i];assert received<=rel and st<=t
            ages.append((t-st)/1e6);rr.append([t,b,rel,st,received,t-st,True])
        else:rr.append([t,b,rel,'','','',False])
    with (out/'causal-plan.csv').open('w') as f:
        c=csv.writer(f);c.writerow(['query_ns','bag_ns','scheduled_ns','source_stamp_ns','source_receive_ns','age_ns','available']);c.writerows(rr)
    def stats(x):
        return dict(rows=len(x),valid=sum(allowed(a) for a in x),unique_stamps=len({a['stamp_ns'] for a in x}),nonincreasing=sum(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(x,x[1:])),frames=sorted({a['frame'] for a in x}),children=sorted({a['child'] for a in x}))
    result=dict(stage='E06-B2-E5-D1',dataset=ds,source_manifest_sha256=sha(run/'full-lio-source-manifest.json'),receipt_sha256=sha(run/'receipt.json'),
      lio_pose_sha256=sha(run/'lio-odom.jsonl'),imu_pose_sha256=sha(run/'imu-odom.jsonl'),causal_plan_sha256=sha(out/'causal-plan.csv'),complete=r['complete'],
      input_clouds_expected=len(original),input_clouds_sent=len(sent),input_counts=r['counts'],expected=len(q),available=len(ages),missing=len(q)-len(ages),
      age_ms_p50_p95_p99_max=np.percentile(ages,[50,95,99,100]).tolist() if ages else None,low_rate=stats(low),high_rate=stats(high),
      resources={k:r.get(k) for k in ('rss_hwm_kib','cpu_s','playback_wall_s')},
      formal_accuracy=False,promotion=False,rank_allowed=False,qualification='candidate causal ZOH availability only; does not certify LIO pose accuracy or timestamp continuity; no reference, no global frame, no seed sent')
    write(out/'result.json',result);print(ds,result,flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
