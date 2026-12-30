"""Diagnose native S3 divergence from retained score, original timestamp inventory and F2 sample support.
No inference of internal bias/covariance from pose-only logs. No runtime change.
"""
import bisect,csv,json,sys
from pathlib import Path
from collections import Counter
import numpy as np
from e06_b2e5b_runtime import load_catalog,read,sha
from e06_b2d2c_audit import rows,valid
from scipy.spatial.transform import Rotation

def native(path):
    seq=[];noninc=invalid=0;prev=None
    for x in map(json.loads,path.read_text().splitlines()):
        if x['pose'] is None or x['frame']!='world' or not valid(x['pose']):invalid+=1;continue
        t=x['stamp_ns']
        if prev is not None and t<=prev:noninc+=1;continue
        seq.append((t,np.array(x['pose'])));prev=t
    v=[]
    for (t0,p0),(t1,p1) in zip(seq,seq[1:]):
        dt=(t1-t0)/1e9
        if dt<=.5:
            v.append(dict(stamp_ns=t1,dt_s=dt,speed_mps=float(np.linalg.norm(p1[:3]-p0[:3])/dt),rotation_deg_s=float(np.degrees((Rotation.from_quat(p0[3:]).inv()*Rotation.from_quat(p1[3:])).magnitude())/dt)))
    return seq,v,dict(valid_strict=len(seq),invalid=invalid,noninc=noninc,max_speed_mps=max((x['speed_mps'] for x in v),default=None),speed_p50_p95_p99_mps=np.percentile([x['speed_mps'] for x in v],[50,95,99]).tolist() if v else None)
def sustained(rr,key,threshold):
    run=[]
    for r in rr:
        if not r[key] or float(r[key])<=threshold or (run and int(r['stamp_ns'])-int(run[-1]['stamp_ns'])>500_000_000):run=[]
        if r[key] and float(r[key])>threshold:run.append(r)
        if len(run)==5:return run[0]
    return None
def main(cat,f2,lio,mp,score,out):
    out.mkdir(parents=True,exist_ok=True);m,index=load_catalog('D04',cat);s=read(score/'result.json');seed=read(cat/'seed.json')['stamp_ns']
    assert s['transport_gate'] and s['native_manifest_semantic_equal'] and s['receipts']=={'LIO':sha(lio/'receipt.json'),'MAP':sha(mp/'receipt.json')}
    f=read(f2/'result.json');assert f['stage']=='E06-B2-E5-F2-R1' and f['catalog_sha256']==sha(cat/'manifest.json')
    assert f['support_sha256']==sha(f2/'support.csv') and f['raw_health_sha256']==sha(f2/'raw-health.csv') and f['map_sha256']==m['map_sha256']
    rr=rows(score/'per-epoch.csv');assert len(rr)==5119
    support={int(q['stamp_ns']):q for q in rows(f2/'support.csv')};st=sorted(support)
    gaps={}
    for topic,th in (('/livox/imu',100_000_000),('/livox/lidar',300_000_000)):
        ts=[v[5] for v in index if v[4]==topic]
        gaps[topic]=[(a,b) for a,b in zip(ts,ts[1:]) if b-a>th]
    stats={};native_trace={}
    for name,p in [('LIO',lio),('MAP',mp)]:
        seq,v,stats[name]=native(p/'lio-odom.jsonl');native_trace[name]=v
    events=[]
    for name,key in [('LIO','lio_xyz_m'),('MAP','map_xyz_m')]:
        for threshold in (.30,1.,10.,100.,1000.,10000.):
            e=sustained(rr,key,threshold)
            if e is None:continue
            t=int(e['stamp_ns']);i=bisect.bisect_right(st,t)-1;z=support[st[i]] if i>=0 and t-st[i]<=1_100_000_000 else {}
            g={topic:[dict(end_ns=b,duration_s=(b-a)/1e9,relative_to_event_s=(b-t)/1e9) for a,b in gg if abs(b-t)<=10_000_000_000] for topic,gg in gaps.items()}
            speeds=[x['speed_mps'] for x in native_trace[name] if abs(x['stamp_ns']-t)<=2_000_000_000]
            events.append(dict(method=name,threshold_m=threshold,stamp_ns=t,since_seed_s=(t-seed)/1e9,error_m=float(e[key]),sample_reference_support_0_5=float(z['reference_support_0.5']) if z.get('reference_support_0.5') else None,sample_age_s=(t-st[i])/1e9 if z else None,nearby_raw_gaps=g,native_speed_median_mps=float(np.median(speeds)) if speeds else None))
    for name,v in native_trace.items():
        with (out/f'{name}-native-speed.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=list(v[0]));w.writeheader();w.writerows(v)
    result=dict(stage='E06-B2-E5-G3-R1-divergence',dataset='D04',events=events,native_pose_speed=stats,raw_gap_counts={k:len(v) for k,v in gaps.items()},score_sha256=sha(score/'result.json'),support_sha256=sha(f2/'support.csv'),native_log_sha256={k:sha(p/'native.log') for k,p in [('LIO',lio),('MAP',mp)]},qualification='sustained 5 successive scored epochs, inter-epoch gap <=0.5s; native speed computed only from monotonic raw lidar-rate pose pairs <=0.5s; reference sample from F2 is retrospective rigid-header geometry proxy, temporal association not causality; no bias or covariance logged',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(result,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
