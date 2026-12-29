"""Admit only E5-D1 frozen causal witnesses for full catalog; never interpolate missing scans."""
import csv,json
from pathlib import Path
import numpy as np
import yaml
from e06_b2c_causal import make_plan,PARAM
from e06_b2e5b_runtime import CATALOG_SHA,sha,read
LOCK={
'D03':('a3d832fb952fc9703853b51eb27d73ee52723ddebd1c210c59a332ba0853771c','558302d1c237b5f9f3b44750296822543bde717c8d4c73a2886173f72ad56b36','3cb11c2416ce2671f863294c92649df2f8ea7a0202d88c496e3adf91a70705e9','fcedfd4042121d5b63db492461b8c37ef8f925587a373696d1795be972668b33',2029,0),
'D04':('716fc184e631c39e0df3a698bf9548651f969e404d6b84c360b650bdc4676192','92e096fa8235da37fd1fbeb3847a94f2c83ca41605a37e2afdbdf3c7c75f8fb4','fe82afc2a2348799e1949f1ba15aa6cfa0122a070c15a0ded64100b787b7c47d','c36a22a4c77b074c6f8a0327dc021c186e266a2f509332636c5e32552b65baf9',5112,7)}
def from_full(ds,lio,audit,m,queries):
    a,b,c,d,n,missing=LOCK[ds]
    for p,x in [(lio/'full-lio-source-manifest.json',a),(lio/'receipt.json',b),(lio/'imu-odom.jsonl',c),(audit/'causal-plan.csv',d),(lio/'params.yaml',PARAM)]:assert sha(p)==x
    src=read(lio/'full-lio-source-manifest.json');r=read(lio/'receipt.json');j=read(audit/'result.json')
    assert src['stage']=='E06-B2-E5-D1' and src['dataset']==r['dataset']==j['dataset']==ds and src['catalog_sha256']==m['catalog_sha256']==CATALOG_SHA[ds]
    assert src['sensor_index_sha256']==m['sensor_index_sha256'] and src['counts']['/livox/imu']==m['counts']['/livox/imu']
    assert [x['db3_sha256'] for x in src['source_parts']]==[x['db3_sha256'] for x in m['source_parts']]
    assert not any(src[k] for k in ('map_access','seed_access','reference_access')) and not any(r[k] for k in ('map_access','seed_access','reference_access'))
    assert r['stage']=='E06-B1-R1-S3-LIO-only' and r['complete'] and r['smoke_pass'] and r['manifest_sha256']==a and r['tape_sha256']==src['tape_sha256']
    assert (j['source_manifest_sha256'],j['receipt_sha256'],j['imu_pose_sha256'],j['causal_plan_sha256'],j['available'],j['missing'])==(a,b,c,d,n,missing)
    params=yaml.safe_load((lio/'params.yaml').read_text())['/**']['ros__parameters']
    data=[json.loads(l) for l in (lio/'imu-odom.jsonl').read_text().splitlines()];assert len(data)==r['imu_outputs']
    plan,miss=make_plan(data,queries,r,np.asarray(params['lio.extrinsic.lidar_imu']))
    wit=list(csv.DictReader((audit/'causal-plan.csv').open()));assert len(queries)==len(wit)+1
    assert queries[0][0] in plan and [(int(x['query_ns']),int(x['bag_ns'])) for x in wit]==queries[1:]
    for x in wit:
        t=int(x['query_ns'])
        assert (t in plan)==(x['available']=='True')
        if t in plan:
            p=plan[t]
            assert (p['source_stamp_ns'],p['source_recv_mono_ns'],p['source_deadline_mono_ns'],p['source_age_ns'])==tuple(int(x[k]) for k in ('source_stamp_ns','source_receive_ns','scheduled_ns','age_ns'))
    assert len(plan)==n+1 and len(miss)==missing
    return plan,miss,r
