"""Frozen LIO causal scan-clock prediction, not a newly measured or ground-truth pose."""
import bisect,json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import yaml
LOCKS={
'D03':('7d863b0c8b939b472ae375cfb4dc404fdcd8cc9e5257373cb6e52beb1d8ef96e','4f1355ce2cd4ec3041c86b1e507cf4cd8b1eb14e62afc47025a5490378611c0d'),
'D04':('ede6bec717753deccaeb954b75525a7a80c6b57465aae131a83e9348c8ed57ec','b2e06d446b8c2ea9df7b8b6ce048079b05093e7ae9e34178b7411cf2cae308cf')}
PARAM='6258f95faa3cf2da0d6913a2cfb7b36b2fb1cd4b6564e46dc108ded950652d9d'
def make_plan(rows,queries,receipt,ext,age_limit_ns=100_000_000):
    # Causal availability in original frozen replay wall time. Only message delivery
    # which would have happened before this cloud's *bag arrival* is considered.
    # Query-time TF represents a bounded zero-order-hold prediction, not an
    # observation at the query epoch. The witness retains original time and age.
    assert all(a[0]<b[0] and a[1]<=b[1] for a,b in zip(queries,queries[1:]))
    assert all(x['pose'] is not None and x['frame']=='world' and x['stamp_ns']>0 and all(map(math.isfinite,x['pose'])) and abs(np.linalg.norm(x['pose'][3:])-1)<.01 for x in rows)
    assert all(a['stamp_ns']<b['stamp_ns'] for a,b in zip(rows,rows[1:]))
    rr=sorted(rows,key=lambda r:r['recv_mono_ns'])
    ts=[];by={};i=0;plan={};miss=[]
    Ril=Rotation.from_matrix(np.asarray(ext[3:]).reshape(3,3))
    for t,bag in queries:
        deadline=receipt['schedule_mono_ns']+bag-receipt['first_bag_ns']
        while i<len(rr) and rr[i]['recv_mono_ns']<=deadline:
            r=rr[i];bisect.insort(ts,r['stamp_ns']);by[r['stamp_ns']]=r;i+=1
        j=bisect.bisect_right(ts,t)
        if not j or t-ts[j-1]>age_limit_ns:
            miss.append(dict(query_ns=t,bag_ns=bag,reason='no fresh causal source'));continue
        a=by[ts[j-1]];v=np.asarray(a['pose']);R=Rotation.from_quat(v[3:]);p=v[:3]+R.apply(ext[:3]);q=(R*Ril).as_quat()
        plan[t]=dict(query_ns=t,bag_ns=bag,source_stamp_ns=a['stamp_ns'],source_recv_mono_ns=a['recv_mono_ns'],source_deadline_mono_ns=deadline,source_age_ns=t-a['stamp_ns'],pose=[*p.tolist(),*q.tolist()])
    return plan,miss

def from_artifact(ds,path,m,manifest_sha,queries):
    from e06_tape import sha
    r=json.loads((path/'receipt.json').read_text());assert r['dataset']==ds
    assert r['stage']=='E06-B1-R1-S3-LIO-only' and r['complete'] and r['smoke_pass'] and not any(r[k] for k in ('map_access','seed_access','reference_access'))
    assert r['manifest_sha256']==manifest_sha and r['tape_sha256']==m['tape_sha256']
    assert r['counts']=={x:m['counts'][x] for x in ('/livox/lidar','/livox/imu')}
    assert (sha(path/'receipt.json'),sha(path/'imu-odom.jsonl'))==LOCKS[ds] and sha(path/'params.yaml')==PARAM
    params=yaml.safe_load((path/'params.yaml').read_text())['/**']['ros__parameters']
    ext=np.asarray(params['lio.extrinsic.lidar_imu']);assert ext.shape==(12,)
    rows=[json.loads(l) for l in (path/'imu-odom.jsonl').read_text().splitlines()]
    assert len(rows)==r['imu_outputs']
    plan,miss=make_plan(rows,queries,r,ext)
    return plan,miss,r
