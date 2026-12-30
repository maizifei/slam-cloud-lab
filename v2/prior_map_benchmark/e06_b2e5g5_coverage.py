"""Whole-sequence evaluator-only map-support strata. Truth is never a runtime gate."""
import csv,json,sqlite3,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from e06_b2e5b_runtime import verify_runtime,sha,read,CATALOG_SHA
from e06_b2e3b_map import read_pcd
from e06_b2e5f2_geometry import xyz
from e06_b2d2c_audit import rows,valid

def strata(s):
    if s is None:return 'UNAVAILABLE'
    if s<.25:return 'LOW_0_25'
    if s<.75:return 'MID_25_75'
    return 'HIGH_75_100'

def labels(path,epochs,ds,stage):
    r=read(path/'result.json');assert r['dataset']==ds and r['stage']==stage and r['metrics']['expected']==len(epochs)
    z={int(v['stamp_ns']):v for v in rows(path/'per-epoch.csv')}
    assert set(z)==set(epochs) and len(z)==len(rows(path/'per-epoch.csv'))
    c=Counter(v['class'] for v in z.values());assert all(c[k]==r['metrics'][k] for k in ('correct','danger','intermediate','missing'))
    return z,dict(result_sha=sha(path/'result.json'),epochs_sha=sha(path/'per-epoch.csv'),stage=stage,metrics=r['metrics'])

def stratify(records,groups):
    res={}
    for name,lab in groups.items():
        by=defaultdict(Counter)
        for v in records:by[v['stratum']][lab[v['stamp_ns']]['class']]+=1
        res[name]={q:dict(expected=sum(c.values()),**{k:c[k] for k in ('correct','danger','intermediate','missing')},correct_rate=c['correct']/sum(c.values()),danger_rate=c['danger']/sum(c.values())) for q,c in by.items()}
    return res

def main(ds,rt,ev,s1,s4,s5,out):
    out.mkdir(parents=True,exist_ok=True);m=read(ev/'manifest.json');meta=verify_runtime(ds,rt)
    assert sha(ev/'manifest.json')==meta['catalog_sha256']==CATALOG_SHA[ds] and m['map_sha256']==meta['map_sha256']
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(rt/f)==meta[k]
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    seed=read(rt/'seed.json')['stamp_ns'];ref={int(v['stamp_ns']):np.array([float(v[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for v in rows(ev/'reference.csv')}
    epochs=sorted(set(ref)&{int(v['stamp_ns']) for v in rows(ev/'clouds.csv') if int(v['stamp_ns'])>seed});assert len(epochs)==m['postseed_reference_epochs'] and all(valid(ref[t]) for t in epochs)
    keep=set(epochs);tree=cKDTree(read_pcd(rt/'map.pcd'));rec=[]
    with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        for t,data in db.execute('SELECT stamp_ns,data FROM packets WHERE topic=? ORDER BY seq',(meta['s1_cloud_topic'],)):
            if t not in keep:continue
            raw,offset=xyz(ds,data,t);f=np.isfinite(raw).all(axis=1);p=raw[f];rr=np.linalg.norm(p,axis=1);p=p[(rr>=.3)&(rr<=80.)]
            z=dict(stamp_ns=t,raw_points=len(raw),valid_range_points=len(p),sample_points=min(len(p),2048),offset_gt_200ms=int(np.sum(offset>200_000_000)),support_0_2=None,support_0_5=None,support_1_0=None)
            if len(p):
                p=p[np.linspace(0,len(p)-1,min(2048,len(p)),dtype=int)];g=ref[t]
                d=tree.query(Rotation.from_quat(g[3:]).apply(p)+g[:3],k=1,workers=1)[0]
                for x,k in ((.2,'support_0_2'),(.5,'support_0_5'),(1.,'support_1_0')):z[k]=float(np.mean(d<=x))
            z['stratum']=strata(z['support_0_5']);rec.append(z)
    assert sorted(v['stamp_ns'] for v in rec)==epochs
    with (out/'support-all.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rec[0]));w.writeheader();w.writerows(rec)
    # Only after support strata finalized, load independent native score labels.
    sources=[('S1_ONLINE',s1,'E06-B2-E5-D2-S1'),('S4_OFFLINE' if ds=='D03' else 'S4_ONLINE',s4,'E06-B2-E5-B' if ds=='D03' else 'E06-B2-E5-E3'),('S5_OFFLINE' if ds=='D03' else 'S5_LIO_DELTA_ONLINE',s5,'E06-B2-E5-C' if ds=='D03' else 'E06-B2-E5-E2-R1')]
    groups={};locks={}
    for name,p,stage in sources:
        groups[name],locks[name]=labels(p,epochs,ds,stage)
    result=dict(stage='E06-B2-E5-G5',dataset=ds,expected=len(epochs),sample_policy='all reference epochs; finite 0.3-80 m, fixed up to 2048 original points; rigid reference header pose; nearest 0.2/0.5/1m',strata_policy='0.5m support: LOW<.25, MID [.25,.75), HIGH>=.75; empty unavailable',counts=dict(Counter(v['stratum'] for v in rec)),metrics=stratify(rec,groups),source_locks=locks,map_sha256=m['map_sha256'],catalog_sha256=meta['catalog_sha256'],support_sha256=sha(out/'support-all.csv'),qualification='reference-based map support is evaluation-only, not runtime detection; no true visibility or motion compensation, thresholds diagnostic, no causal inference or fairness claim across differing online/offline and cloud representations; all expected epochs retained',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(ds,result,flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
