"""Full-sequence independent scoring, frozen catalog and fixed 120 s windows."""
import csv,json,sys
from pathlib import Path
import numpy as np
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5b_runtime import CATALOG_SHA
from e06_b2e2b_score import tum
from e06_b2e3b_native_score import mola_resources,nearest
def main(ds,ev,run,out):
    out.mkdir(parents=True,exist_ok=True);m=read(ev/'manifest.json')
    assert sha(ev/'manifest.json')==CATALOG_SHA[ds] and m['dataset']==ds
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    rt=read(run/'full-runtime-manifest.json');s=read(run/'full-seed.json')
    assert rt['catalog_sha256']==CATALOG_SHA[ds] and rt['sensor_index_sha256']==m['sensor_index_sha256'] and rt['map_sha256']==m['map_sha256']
    assert rt['seed_sha256']==sha(run/'full-seed.json')==m['seed_sha256'] and rt['selected_only'] and not rt['reference_access']
    r=read(run/'receipt.json');assert r['stage']=='E06-B2-E5-B-S4' and r['dataset']==ds and r['catalog_sha256']==CATALOG_SHA[ds] and r['source_manifest_sha256']==sha(run/'full-runtime-manifest.json')
    assert r['seed_sha256']==m['seed_sha256'] and r['source_map_sha256']==m['map_sha256'] and not r['reference_access']
    seed=s['stamp_ns'];assert r['seed_stamp_ns']==seed
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')};assert all(valid(x) for x in refs.values())
    expected={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(ev/'clouds.csv') if int(x['stamp_ns'])>=seed}
    epochs=sorted(set(expected)&set(refs)-{seed});assert len(epochs)==m['postseed_reference_epochs']
    inv=run/'cloud-inventory.csv';actual={}
    if inv.exists():
        assert sha(inv)==r['cloud_inventory_sha256'];actual={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(inv)}
        assert actual==expected
    raw=[];invalid=0;native=run/'native-tum.txt'
    if native.exists():
        assert sha(native)==r['native_tum_sha256'];raw,invalid=tum(native)
    ts=np.array(sorted(actual),dtype=np.int64);err={};unmatched=duplicate=seedrows=0
    for t,p in raw:
        if not len(ts):unmatched+=1;continue
        q=nearest(ts,t)
        if abs(t-q)>1_000_000 or q not in refs:unmatched+=1;continue
        if q==seed:seedrows+=1;continue
        if q in err:duplicate+=1;continue
        e=error(p,refs[q]);e['class']='correct' if e['xyz_m']<=.15 and e['angle_deg']<=2 else ('danger' if e['xyz_m']>.30 or e['angle_deg']>5 else 'intermediate');err[q]=e
    windows=read(ev/'windows.json');assert sum(x['postseed_reference_epochs'] for x in windows)==len(epochs)
    stats=[]
    for w in windows:
        ep=[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']];assert len(ep)==w['postseed_reference_epochs']
        stats.append(dict(**w,metrics=summarize(err,ep)))
    d=dict(stage='E06-B2-E5-B',dataset=ds,method='S4',metrics=summarize(err,epochs),windows=stats,complete=r['complete'],returncode=r.get('returncode'),
      map_unchanged=r.get('map_unchanged',False),unmatched=unmatched,duplicate=duplicate,invalid=invalid,seedrows=seedrows,resources=mola_resources(run),
      catalog_sha256=CATALOG_SHA[ds],receipt_sha256=sha(run/'receipt.json'),runtime_manifest_sha256=sha(run/'full-runtime-manifest.json'),
      formal_accuracy=False,promotion=False,rank_allowed=False,qualification='native offline full catalog, one known seed, no reseed, no alignment; windows diagnostic only; missing retained')
    (out/'result.json').write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        c=csv.writer(f);c.writerow(['stamp_ns','class','xyz_m','angle_deg'])
        for t in epochs:
            x=err.get(t,{});c.writerow([t,x.get('class','missing'),x.get('xyz_m'),x.get('angle_deg')])
    print(ds,d['metrics'],flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
