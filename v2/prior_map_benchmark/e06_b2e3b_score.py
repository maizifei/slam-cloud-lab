"""Evaluator-only D04 map coverage sensitivity: full denominator, no GT runtime."""
import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
import yaml
from e06_b2d2c_audit import read,rows,jsonrows,sha,unique_inventory,valid,error,summarize
from e06_b2e2b_score import pose_close,stable
from e06_b2e3a_mask import STAGE as MASK_STAGE
from e06_b2e3b_native import STAGE,MAP_LOCK
from e06_b2e3b_map import PROFILES

def coverage_index(cov,manifest,refs,seed):
    assert sha(cov/'result.json')=='e089e89a07306fcb9c56df36c28bd0467b11dfb968e50f4d83c5ce38bb9f8fa8'
    r=read(cov/'result.json')
    assert r['dataset']=='D04' and r['map_profiles_sha256']==MAP_LOCK and r['source_manifest_sha256']==manifest
    assert sha(cov/'per-scan-coverage.csv')==r['per_scan_coverage_sha256']
    rr=rows(cov/'per-scan-coverage.csv');out={}
    for mode in ('HEADER_RIGID','POINT_TIME_INTERPOLATED'):
        out[mode]={}
        for profile in PROFILES:
            q=[x for x in rr if x['reference_mode']==mode and x['mask_profile']==profile]
            d={int(x['stamp_ns']):x for x in q};assert len(d)==len(q)==len(refs)+1 and set(d)==set(refs)|{seed}
            assert all(0<=int(x['hit_050'])<=int(x['points_evaluated'])<=int(x['sampled_points']) for x in q)
            out[mode][profile]={t:int(x['hit_050'])/int(x['points_evaluated']) if int(x['points_evaluated']) else None for t,x in d.items()}
    return r,out

def strata(e,epochs,coverage):
    limits=[(0,.25),(.25,.5),(.5,.75),(.75,1.000000001)]
    bins={f'{lo:.2f}-{min(hi,1):.2f}':summarize(e,[t for t in epochs if coverage[t] is not None and lo<=coverage[t]<hi]) for lo,hi in limits}
    bins['unavailable']=summarize(e,[t for t in epochs if coverage[t] is None])
    assert sum(x['expected'] for x in bins.values())==len(epochs)
    return bins

def main(ev,root,cov,out,profiles=None):
    profiles=tuple(PROFILES if profiles is None else profiles)
    assert profiles and profiles[0]=='FULL' and len(profiles)==len(set(profiles)) and set(profiles)<=set(PROFILES)
    m=read(ev/'manifest.json');mh=sha(ev/'manifest.json')
    assert m['dataset']=='D04' and sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    assert len(refs)==m['reference_rows'] and all(valid(x) for x in refs.values())
    clouds=unique_inventory(rows(ev/'clouds.csv'));seed=read(root/'FULL'/'source-seed.json')['stamp_ns']
    expected={t:b for t,b in clouds.items() if t>=seed};epochs=sorted(set(refs)&set(expected)-{seed})
    assert len(epochs)==432 and seed in refs
    cr,cv=coverage_index(cov,mh,epochs,seed);assert cr['source_seed_sha256']==m['seed_sha256'] and cr['reference_sha256']==m['reference_sha256']
    fixed=None;raw_lock=None;err={};results={};paired={}
    for profile in profiles:
        p=root/profile;r=read(p/'receipt.json');s=read(p/'source-seed.json');z=read(p/'seed-intervention.json');v=read(p/'map-variant.json')
        assert r['stage']==STAGE+'-S1' and r['dataset']=='D04' and r['method']=='NDT_OMP'
        assert r['reference_runtime_access'] is False and not r['formal_accuracy'] and not r['promotion'] and r['map_unchanged']
        assert r['manifest_sha256']==mh and r['map_sha256']==m['map_sha256']
        assert r['map_variant']==v and v['profile']==profile and v['stage']==STAGE and v['map_profiles_sha256']==MAP_LOCK and not v['reference_access']
        assert v['source_map_sha256']==m['map_sha256'] and v['source_seed_sha256']==m['seed_sha256'] and v['source_manifest_sha256']==mh
        lock=cr['map_profiles'][profile];assert v['selected_map_sha256']==lock['map_sha256'] and v['points']==lock['points'] and v['records_sha256']==lock['records_sha256']
        assert sha(p/'source-seed.json')==m['seed_sha256']==r['seed_sha256']==z['source_seed_sha256']
        assert r['seed_intervention']==z and z['profile']=='EXACT' and z['base_pose_xyzw']==s['pose_xyzw'] and pose_close(z['applied_pose_xyzw'],s['pose_xyzw'])
        assert z['map_translation_m']==[0.,0.,0.] and z['map_yaw_deg']==0 and r['seed_stamp_ns']==z['seed_stamp_ns']==s['stamp_ns']==seed
        g=read(p/'mask-intervention.json');assert r['scan_mask']==g and g['stage']==MASK_STAGE and g['profile']=='CONTROL'
        witness=rows(p/'mask-cloud-witness.csv');assert sha(p/'mask-cloud-witness.csv')==g['cloud_witness_sha256'] and unique_inventory(witness)==clouds
        assert all(x['source_points']==x['kept_points'] and x['source_valid']==x['kept_valid'] and x['source_records_sha256']==x['selected_records_sha256'] and x['extra_anchor_count']=='0' for x in witness)
        raw=(sha(p/'mask-cloud-witness.csv'),g['imu_raw_count'],g['imu_raw_stream_sha256'])
        if raw_lock is None:raw_lock=raw
        else:assert raw_lock==raw,'raw point/IMU stream changed'
        params=yaml.safe_load((p/'params.yaml').read_text());mp=params['/**']['ros__parameters'].pop('map_path')
        assert str(mp).endswith('/variants/'+profile+'/map.pcd'),mp
        f=dict(binary=r['binary_sha256'],params_except_map_path=params,lio_receipt=r['lio_receipt_sha256'],lio_pose=r['lio_pose_sha256'],tf_plan=sha(p/'tf-plan.jsonl'))
        if fixed is None:fixed=f
        else:assert f==fixed,'non-map factor changed'
        assert r['external_odom'] and r['seed_sent']==1 and r['seed_ack'] and r['seed_anchor_tf']
        sends=rows(p/'cloud-sends.csv');sent={int(x['stamp_ns']):x for x in sends}
        assert unique_inventory(sends)==clouds and r['sent_clouds']==len(clouds)
        assert {t for t,x in sent.items() if x['seed_admitted']=='1'}==set(expected)
        assert r['sent_imu']==g['imu_raw_count']==m['counts']['/livox/imu'] and r['tf_emitted']==r['odom_expected']==r['odom_available']==len(expected) and r['complete']
        trace=jsonrows(p/'poses.jsonl');assert any(x['seed_ack_phase'] and x['stamp_ns']==seed and pose_close(x['pose'],s['pose_xyzw']) for x in trace)
        e={};unmatched=duplicate=invalid=0
        for x in trace:
            if x['seed_ack_phase'] or x['stamp_ns']==seed:continue
            t=x['stamp_ns'];q=np.asarray(x['pose'])
            if x['frame']!='map' or t not in expected:unmatched+=1;continue
            if not valid(q):invalid+=1;continue
            if t in e:duplicate+=1;continue
            if t not in refs:unmatched+=1;continue
            k=error(q,refs[t]);d=k['xyz_m'];angle=k['angle_deg']
            k['class']='correct' if d<=.15 and angle<=2 else ('danger' if d>.30 or angle>5 else 'intermediate')
            k['send_to_output_ms']=(x['recv_mono_ns']-int(sent[t]['sent_mono_ns']))/1e6;e[t]=k
        err[profile]=e;results[profile]=dict(map_variant=v,metrics=summarize(e,epochs),initial_capture=stable(e,epochs,seed),
            support_bins={mode:strata(e,epochs,cv[mode][profile]) for mode in cv},
            diagnostics=dict(receipt_sha256=sha(p/'receipt.json'),unmatched=unmatched,duplicate=duplicate,invalid=invalid,rss_hwm_kib=r.get('rss_hwm_kib'),cpu_ticks=r.get('cpu_ticks'),clock_ticks_per_sec=r.get('clock_ticks_per_sec'),wall_s=r.get('playback_wall_s'),reinit_true_events=r.get('reinit_true_events'),native_odom_seed_attempts=r.get('native_odom_seed_attempts')))
    for p in profiles[1:]:
        common=sorted(set(err['FULL'])&set(err[p]))
        paired[p]=dict(common=len(common),full=summarize(err['FULL'],common),subset=summarize(err[p],common))
    result=dict(stage=STAGE,dataset='D04',method='S1',expected=len(epochs),profiles=list(profiles),results=results,full_common=paired,fixed_input_lock=fixed,raw_input_lock=raw_lock,
        coverage_receipt_sha256=sha(cov/'result.json'),coverage_csv_sha256=cr['per_scan_coverage_sha256'],formal_accuracy=False,promotion=False,rank_allowed=False,
        qualification='single clip, exact seed, unmodified sensor streams and causal frozen LIO, distinct immutable map geometry only; nearest-point support reference-conditioned, never runtime; diagnostic resources not formal performance')
    out.mkdir(parents=True,exist_ok=True);(out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=['profile','stamp_ns','header_support_050','point_time_support_050','class','xyz_m','xy_m','z_m','angle_deg','send_to_output_ms']);w.writeheader()
        for p in profiles:
            for t in epochs:w.writerow(dict(profile=p,stamp_ns=t,header_support_050=cv['HEADER_RIGID'][p][t],point_time_support_050=cv['POINT_TIME_INTERPOLATED'][p][t],**err[p].get(t,{'class':'missing'})))
    print({p:[r['metrics']['matched'],r['metrics']['correct'],r['metrics']['danger']] for p,r in results.items()})

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
