"""Native Super-LIO MAP_OFF/MAP_ON strictly paired single-factor full-sequence score."""
import csv,json,sys,re
from collections import Counter
from pathlib import Path
import numpy as np
import yaml
from e06_b2e5g3_score import load_native,interp
from e06_b2d2c_audit import sha,read,rows,valid,error,summarize
from e06_b2e5f1_diagnose import cls
from e06_b2e5b_runtime import CATALOG_SHA
LOCKS={
'D03':('73ff243431d146c33294a1c37e1ce5810c9c80096fc6d1c1ab1c11d3497027db',{'/livox/lidar':2030,'/livox/imu':20305},'086ce2588859359f8a01ae6f46398c5ac3c24c174130f424ccedba6749af5c12',2009),
'D04':('0a32544ad559f970951c661ffc8b50aa7314b0c50389dd3d6a534e9c39aa6a5c',{'/livox/lidar':5196,'/livox/imu':135602},'4cf2255f5577349c4619acfa9f5f92812c78bcee45c7fdad0c2fc3503844f219',5119)}
def audit(ds,p,profile,m):
    r=read(p/'receipt.json');rt=read(p/'paired-runtime-manifest.json')
    assert r['stage']=='E06-B2-E5-G6-S3' and r['dataset']==rt['dataset']==ds and r['profile']==profile
    assert r['map_update_requested']==(profile=='MAP_ON') and not r['save_map_requested'] and not r['reference_access']
    assert r['mode']=='MAP' and r['map_access'] and r['seed_access'] and r['native_build_reused']
    assert sha(p/'paired-runtime-manifest.json')==r['manifest_sha256'] and r['tape_sha256']==rt['tape_sha256']==LOCKS[ds][0] and rt['catalog_sha256']==CATALOG_SHA[ds]
    assert rt['map_sha256']==m['map_sha256']==r['prior_map_sha256'] and rt['seed_sha256']==m['seed_sha256']==r['seed_sha256']
    assert r['prior_map_file_unchanged'] and r['map_unchanged']
    assert r['native_binary_sha256']=='6345ae5eff5a4e8c1096466ed81da1c44da82ac4a95af53f1249467260633280'
    assert sha(p/'params.yaml')==r['params_sha256'] and sha(p/'native.log')==r['native_log_sha256']
    for k,h in r['pose_sha256'].items():assert sha(p/k)==h
    cfg=yaml.safe_load((p/'params.yaml').read_text())['/**']['ros__parameters']
    assert cfg['lio.relocation.update_map']==(profile=='MAP_ON') and not cfg['lio.map.save_map']
    log=(p/'native.log').read_text(errors='replace')
    delay=[int(v) for v in re.findall(r'Update map Delay:\s*(\d+)\s*%',log)]
    assert delay==r['map_update_delay_trace'] and r['map_update_delay_complete']==(delay==list(range(1,101)))
    if profile=='MAP_OFF':assert not delay
    calls=max((v['calls'] for v in r['native_update_timing']),default=0)
    witness=dict(delay_calls=len(delay),delay_complete=r['map_update_delay_complete'],observed_update_calls=calls or None,post_delay_path_reached=bool(r['map_update_delay_complete'] and calls>100),exact_insert_count_observed=False,mean_update_ms=r['native_update_timing'])
    return r,rt,cfg,witness
def main(ds,off,on,ev,coverage,out):
    out.mkdir(parents=True,exist_ok=True);m=read(ev/'manifest.json');assert sha(ev/'manifest.json')==CATALOG_SHA[ds] and sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    ar=[audit(ds,p,name,m) for p,name in [(off,'MAP_OFF'),(on,'MAP_ON')]]
    a,b=ar[0][0],ar[1][0];assert ar[0][1]==ar[1][1] and a['seed_stamp_ns']==b['seed_stamp_ns'] and a['upstream_config_sha256']==b['upstream_config_sha256']
    pa,pb=ar[0][2],ar[1][2];assert {k:v for k,v in pa.items() if k!='lio.relocation.update_map'}=={k:v for k,v in pb.items() if k!='lio.relocation.update_map'}
    ext=np.array(pa['lio.extrinsic.lidar_imu'])
    seed=a['seed_stamp_ns'];ref={int(v['stamp_ns']):np.array([float(v[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for v in rows(ev/'reference.csv')}
    epochs=sorted(set(ref)&{int(v['stamp_ns']) for v in rows(ev/'clouds.csv') if int(v['stamp_ns'])>seed});assert len(epochs)==LOCKS[ds][3] and all(valid(ref[t]) for t in epochs)
    cv=read(coverage/'result.json');assert cv['dataset']==ds and cv['stage']=='E06-B2-E5-G5' and cv['catalog_sha256']==CATALOG_SHA[ds] and cv['map_sha256']==m['map_sha256'] and sha(coverage/'support-all.csv')==cv['support_sha256']
    strata={int(v['stamp_ns']):v['stratum'] for v in rows(coverage/'support-all.csv')};assert sorted(strata)==epochs and Counter(strata.values())==cv['counts']
    transport=a['complete'] and b['complete'] and a['counts']==b['counts']==a['expected_counts']==b['expected_counts']==LOCKS[ds][1] and a['stream_sha256']==b['stream_sha256']==LOCKS[ds][2]
    if transport:assert [(v['stamp_ns'],v['bag_ns']) for v in rows(off/'cloud-sends.csv')]==[(v['stamp_ns'],v['bag_ns']) for v in rows(on/'cloud-sends.csv')]
    errs={};metrics={}
    for i,(name,p) in enumerate([('MAP_OFF',off),('MAP_ON',on)]):
        e={};series=load_native(p)
        for t in epochs:
            q=interp(t,series,ext)
            if q is None:continue
            xyz,R,recv,gap=q;v=np.r_[xyz,R.as_quat()]
            if not valid(v):continue
            d=error(v,ref[t]);d['class']=cls(d);e[t]=d
        r,rt,cfg,witness=ar[i];errs[name]=e
        metrics[name]=dict(all=summarize(e,epochs),strata={k:summarize(e,[t for t in epochs if strata[t]==k]) for k in sorted(set(strata.values()))},windows=[dict(**w,metrics=summarize(e,[t for t in epochs if w['begin_ns']<=t<w['end_exclusive_ns']])) for w in read(ev/'windows.json')],native_smoke=r.get('smoke_pass',False),receipt_sha256=sha(p/'receipt.json'),update_witness=witness,resources={k:r.get(k) for k in ('cpu_s','rss_hwm_kib','playback_wall_s')},native_exit_code=r.get('native_exit_code'))
    c=sorted(set(errs['MAP_OFF'])&set(errs['MAP_ON']))
    paired={k:summarize(v,c) for k,v in errs.items()}
    transitions=Counter(errs['MAP_OFF'].get(t,{}).get('class','missing')+'->'+errs['MAP_ON'].get(t,{}).get('class','missing') for t in epochs)
    result=dict(stage='E06-B2-E5-G6',dataset=ds,expected=len(epochs),transport_gate=bool(transport),parameter_single_factor=True,prior_map_files_unchanged=True,metrics=metrics,common=len(c),paired=paired,transitions=dict(transitions),coverage_sha256=cv['support_sha256'],qualification='native static MAP_OFF vs adaptive working-map MAP_ON; identical disk prior, one seed, same original transport, save_map=false, only lio.relocation.update_map differs; separate runners; D03 known cold initialization confound retained; full reference denominators, evaluator-only support, <=20ms interpolation, no absolute alignment or latency claim; update delay/timing evidence is not exact insert count; adaptive track separate from static prior-map',formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','reference_stratum','off_class','off_xyz_m','off_angle_deg','on_class','on_xyz_m','on_angle_deg'])
        for t in epochs:w.writerow([t,strata[t],*[v for z in errs.values() for v in [z.get(t,{}).get('class','missing'),z.get(t,{}).get('xyz_m'),z.get(t,{}).get('angle_deg')]]])
    print(result,flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
