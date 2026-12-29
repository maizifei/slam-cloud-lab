"""Independent full GLIM native score. One seed, exact converted keys; keep LOST/missing."""
import csv,json,sys
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5b_runtime import CATALOG_SHA
from e06_b2e2b_score import tum
def main(ds,ev,run,out):
    out.mkdir(parents=True,exist_ok=True);m=read(ev/'manifest.json')
    assert sha(ev/'manifest.json')==CATALOG_SHA[ds] and m['dataset']==ds
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    rt=read(run/'full-runtime-manifest.json');s=read(run/'full-seed.json')
    assert rt['catalog_sha256']==CATALOG_SHA[ds] and rt['sensor_index_sha256']==m['sensor_index_sha256'] and rt['map_sha256']==m['map_sha256']
    assert rt['seed_sha256']==sha(run/'full-seed.json')==m['seed_sha256'] and rt['selected_only'] and not rt['reference_access']
    r=read(run/'receipt.json');assert r['stage']=='E06-B2-E5-C-S5' and r['dataset']==ds and r['catalog_sha256']==CATALOG_SHA[ds] and r['source_manifest_sha256']==sha(run/'full-runtime-manifest.json')
    seed=s['stamp_ns'];assert r['seed_stamp_ns']==seed and r['seed_sha256']==m['seed_sha256'] and r['source_map_sha256']==m['map_sha256'] and not r['reference_access']
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')};assert all(valid(x) for x in refs.values())
    expected={int(x['stamp_ns']):int(x['bag_ns']) for x in rows(ev/'clouds.csv') if int(x['stamp_ns'])>=seed}
    epochs=sorted(set(expected)&set(refs)-{seed});assert len(epochs)==m['postseed_reference_epochs']
    lookup={};states={};inv=run/'cloud-inventory.csv';unexpected=0
    if inv.exists():
        assert sha(inv)==r['cloud_inventory_sha256'];rr=rows(inv)
        assert {int(x['stamp_ns']):int(x['bag_ns']) for x in rr}==expected and len(rr)==len(expected)
        lookup={int(x['normalized_ns']):int(x['stamp_ns']) for x in rr};assert len(lookup)==len(rr)
    native=run/'native';frames=native/'frames.csv';traj=native/'traj_localization.txt';err={};invalid=unmatched=duplicate=seedrows=offset_rejected=0
    if frames.exists():
        assert sha(frames)==r['frames.csv_sha256']
        for x in rows(frames):
            t=int(x['stamp_ns'])
            if t not in lookup or t in states:unexpected+=1;continue
            states[t]=x['state']
    if traj.exists():
        assert sha(traj)==r['traj_localization.txt_sha256'];raw,invalid=tum(traj)
        ext=np.array(r['nominal_T_lidar_imu']);ri=Rotation.from_quat(ext[3:]).inv()
        for t,p in raw:
            if t not in lookup or t not in states:unmatched+=1;continue
            q=lookup[t]
            if abs(t-q)>1_000_000:offset_rejected+=1;continue
            if q==seed:seedrows+=1;continue
            if q not in refs:unmatched+=1;continue
            if q in err:duplicate+=1;continue
            R=Rotation.from_quat(p[3:])*ri
            e=error(np.r_[p[:3]-R.apply(ext[:3]),R.as_quat()],refs[q])
            e['class']='correct' if e['xyz_m']<=.15 and e['angle_deg']<=2 else ('danger' if e['xyz_m']>.30 or e['angle_deg']>5 else 'intermediate')
            e['state']=states[t];err[q]=e
    windows=read(ev/'windows.json');assert sum(x['postseed_reference_epochs'] for x in windows)==len(epochs)
    stats=[]
    for w in windows:
        ep=[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']];assert len(ep)==w['postseed_reference_epochs']
        stats.append(dict(**w,metrics=summarize(err,ep)))
    result=dict(stage='E06-B2-E5-C',dataset=ds,method='S5',metrics=summarize(err,epochs),windows=stats,complete=r['complete'],returncode=r.get('returncode'),map_unchanged=r.get('map_unchanged',False),
      unmatched=unmatched,duplicate=duplicate,invalid=invalid,seedrows=seedrows,unexpected_frames=unexpected,offset_rejected=offset_rejected,
      frame_states=dict(Counter(states.values())),tracking_correct=sum(x['class']=='correct' and x['state'].upper()=='TRACKING' for x in err.values()),
      resources={k:r.get(k) for k in ('wall_s','user_cpu_s','system_cpu_s','peak_rss_kib')},catalog_sha256=CATALOG_SHA[ds],receipt_sha256=sha(run/'receipt.json'),
      runtime_manifest_sha256=sha(run/'full-runtime-manifest.json'),formal_accuracy=False,promotion=False,rank_allowed=False,
      qualification='original complete raw catalog; original native policy abort-on-IMU-gap, no gap repair/reseed; normalized frame exact key, <=1ms original header, fixed nominal inverse extrinsic; all missing retained')
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        c=csv.writer(f);c.writerow(['stamp_ns','class','xyz_m','angle_deg','state'])
        for t in epochs:
            x=err.get(t,{});c.writerow([t,x.get('class','missing'),x.get('xyz_m'),x.get('angle_deg'),x.get('state')])
    print(ds,result['metrics'],flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
