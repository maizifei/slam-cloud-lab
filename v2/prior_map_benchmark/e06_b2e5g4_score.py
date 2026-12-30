"""Independent S2 full D04 evaluator, retain both output-center interpretations."""
import csv,json,sys
from pathlib import Path
import numpy as np
from e06_b2e5g3_score import interp
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5f1_diagnose import cls
from e06_b2e5b_runtime import CATALOG_SHA
LOCK='0a32544ad559f970951c661ffc8b50aa7314b0c50389dd3d6a534e9c39aa6a5c'
STREAM='4cf2255f5577349c4619acfa9f5f92812c78bcee45c7fdad0c2fc3503844f219'
def main(run,ev,out):
    out.mkdir(parents=True,exist_ok=True);r=read(run/'receipt.json');m=read(ev/'manifest.json');rt=read(run/'paired-runtime-manifest.json')
    assert r['dataset']==m['dataset']==rt['dataset']=='D04' and sha(ev/'manifest.json')==rt['catalog_sha256']==CATALOG_SHA['D04']
    assert r['manifest_sha256']==sha(run/'paired-runtime-manifest.json') and r['tape_sha256']==rt['tape_sha256']==LOCK
    assert rt['map_sha256']==m['map_sha256'] and rt['seed_sha256']==m['seed_sha256'] and not r['reference_access']
    assert r['native_binary_sha256']=='2e56e145f5461d5ffc0ab8fa6153ce49b10ba06f4c63e9929685c2937b355dfa'
    assert sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    seed=r['seed_stamp_ns'];ref={int(v['stamp_ns']):np.array([float(v[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for v in rows(ev/'reference.csv')}
    epochs=sorted(set(ref)&{int(v['stamp_ns']) for v in rows(ev/'clouds.csv') if int(v['stamp_ns'])>seed});assert len(epochs)==5119
    data={}
    for line in (run/'tf.jsonl').read_text().splitlines():
        x=json.loads(line)
        if x['pose'] is not None and x['frame']=='map' and x['child']=='base_link' and x['stamp_ns']>0 and valid(x['pose']):data.setdefault(x['stamp_ns'],x)
    series=np.array(sorted(data),dtype=np.int64),data
    results={};errors={}
    for tag,offset in [('LIDAR_CENTER',(0.,0.,0.)),('IMU_CENTER',(-.011,-.02329,.04412))]:
        ext=np.r_[offset,np.eye(3).ravel()];err={}
        for t in epochs:
            q=interp(t,series,ext)
            if q is None:continue
            p,R,recv,gap=q;v=np.r_[p,R.as_quat()];e=error(v,ref[t]);e['class']=cls(e);err[t]=e
        errors[tag]=err;results[tag]=dict(metrics=summarize(err,epochs),windows=[dict(**w,metrics=summarize(err,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')])
    transport=r['complete'] and r['tiles_unchanged'] and r['stream_sha256']==STREAM and r['counts']==r['expected_counts']=={'/livox/lidar':5196,'/livox/imu':135602}
    assert r['tiles_unchanged']
    result=dict(stage='E06-B2-E5-G4',dataset='D04',expected=5119,transport_gate=bool(transport),native_smoke=r.get('smoke_pass',False),valid_tf_unique=len(data),interpretations=results,receipt_sha256=sha(run/'receipt.json'),tf_sha256=sha(run/'tf.jsonl'),native_exit_code=r.get('native_exit_code'),resources={k:r.get(k) for k in ('cpu_s','rss_hwm_kib','playback_wall_s')},qualification='same original D04 CustomMsg/IMU as G3; native S2 static tiles and one seed; center semantics unresolved: report BOTH, never select lower RMSE; evaluator Slerp<=20ms no extrapolation, all 5119 postseed epochs; not real-time latency',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','lidar_class','lidar_xyz_m','lidar_angle_deg','imu_class','imu_xyz_m','imu_angle_deg'])
        for t in epochs:w.writerow([t,*[v for z in errors.values() for v in [z.get(t,{}).get('class','missing'),z.get(t,{}).get('xyz_m'),z.get(t,{}).get('angle_deg')]]])
    print(result,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
