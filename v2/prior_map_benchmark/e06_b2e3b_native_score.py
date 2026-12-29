"""E3-B3 independent native map sensitivity scoring, same postseed reference as S1."""
import csv,json,re,sys,hashlib
from pathlib import Path
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d2c_audit import read,rows,sha,unique_inventory,valid,error,summarize
from e06_b2e2b_score import pose_close,tum,stable
from e06_b2e3b_score import coverage_index,strata
from e06_b2e3b_map import PROFILES
from e06_b2e3a_mask import STAGE as MASK_STAGE
from e06_b2e3b_replay import STAGE,ROOT,LOCK_SHA,map_locks

def csha(obj):return hashlib.sha256(json.dumps(obj,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
def fixed_inputs(method,p,r):
    g=read(p/'mask-intervention.json')
    f=dict(binary=r['native_binary_sha256'],witness_sha256=sha(p/'mask-cloud-witness.csv'),imu_raw_count=g['imu_raw_count'],imu_raw_stream_sha256=g['imu_raw_stream_sha256'],
           cloud_inventory_sha256=sha(p/'cloud-inventory.csv'),seed_sha256=sha(p/'source-seed.json'))
    if method=='S4':
        env=read(p/'environment.json');mp=env.pop('MOLA_LOAD_MM')
        assert str(mp).endswith('/native-map/native/map.mm')
        f.update(pipeline_sha256=sha(p/'pipeline.yaml'),state_config_sha256=sha(p/'state-estimator.yaml'),installed_config_lock_sha256=sha(p/'installed-config-lock.json'),
            observations_sha256=sha(p/'observations-common.yaml'),environment=env,bag_stream_sha256=r['bag_stream_sha256'],point_times_sha256=sha(p/'point-times.csv'))
        assert f['pipeline_sha256']==r['pipeline_sha256'] and f['state_config_sha256']==r['state_config_sha256'] and f['point_times_sha256']==r['point_times_sha256']
    else:
        f.update(config={x.name:sha(x) for x in sorted((p/'config').glob('*.json'))},converter_sha256=r['converter_sha256'],imu_sha256=r['imu_sha256'],meta_sha256=r['meta_sha256'],command=read(p/'command.json'))
    return f

def nearest(ts,t):
    i=int(np.searchsorted(ts,t))
    return int(ts[min((j for j in (i-1,i) if 0<=j<len(ts)),key=lambda j:abs(int(ts[j])-t))])

def mola_resources(p):
    txt=(p/'native-time.txt').read_text() if (p/'native-time.txt').exists() else ''
    def field(regex,conv):
        m=re.search(regex,txt);return conv(m.group(1)) if m else None
    def elapsed(v):
        a=v.split(':');return sum(float(x)*60**i for i,x in enumerate(reversed(a)))
    return dict(user_cpu_s=field(r'User time \(seconds\): (\S+)',float),system_cpu_s=field(r'System time \(seconds\): (\S+)',float),
        wall_s=field(r'Elapsed \(wall clock\) time \(h:mm:ss or m:ss\): (\S+)',elapsed),
        rss_hwm_kib=field(r'Maximum resident set size \(kbytes\): (\d+)',int))

def main(method,ev,root,cov,out,profiles=None):
    profiles=tuple(PROFILES if profiles is None else profiles)
    assert profiles and profiles[0]=='FULL' and len(profiles)==len(set(profiles)) and set(profiles)<=set(PROFILES)
    assert method in ('S4','S5')
    locks=map_locks()[method];assert sha(ROOT/'baseline-input-locks.json')=='b02cd606c54e86bf21435bfe639e5ef415bd77fa7c340efb769d43f4717cdb48'
    baseline=read(ROOT/'baseline-input-locks.json')
    m=read(ev/'manifest.json');mh=sha(ev/'manifest.json')
    assert m['dataset']=='D04' and sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    assert len(refs)==m['reference_rows'] and all(valid(x) for x in refs.values())
    clouds=unique_inventory(rows(ev/'clouds.csv'));seed=read(root/'FULL'/'source-seed.json')['stamp_ns']
    expected={t:b for t,b in clouds.items() if t>=seed};epochs=sorted(set(refs)&set(expected)-{seed});ts=np.array(sorted(expected),dtype=np.int64)
    assert len(epochs)==432 and seed in refs
    cr,cv=coverage_index(cov,mh,epochs,seed);assert cr['source_seed_sha256']==m['seed_sha256'] and cr['reference_sha256']==m['reference_sha256']
    err={};results={};paired={}
    for profile in profiles:
        p=root/profile;r=read(p/'receipt.json');s=read(p/'source-seed.json');z=read(p/'seed-intervention.json');v=read(p/'map-variant.json');lock=locks[profile]
        assert r['stage']==STAGE+'-'+method and r['dataset']=='D04' and r['native_map_lock_sha256']==LOCK_SHA
        assert r['reference_access'] is False and not r['formal_accuracy'] and not r['promotion'] and r['map_unchanged']
        assert r['source_manifest_sha256']==mh and r['source_map_sha256']==m['map_sha256']
        assert r['map_variant']==v==lock['map_variant'] and lock['geometry_pass'] and v['profile']==profile
        assert v['source_manifest_sha256']==mh and v['source_map_sha256']==m['map_sha256'] and v['source_seed_sha256']==m['seed_sha256']
        info=cr['map_profiles'][profile];assert v['selected_map_sha256']==info['map_sha256'] and v['records_sha256']==info['records_sha256'] and v['points']==info['points']
        assert sha(p/'source-seed.json')==m['seed_sha256']==r['seed_sha256']==z['source_seed_sha256']
        assert r['seed_intervention']==z and z['profile']=='EXACT' and z['base_pose_xyzw']==s['pose_xyzw'] and pose_close(z['applied_pose_xyzw'],s['pose_xyzw'])
        assert z['map_translation_m']==[0.,0.,0.] and z['map_yaw_deg']==0 and r['seed_stamp_ns']==z['seed_stamp_ns']==s['stamp_ns']==seed and s['bag_ns']==z['seed_bag_ns']
        g=read(p/'mask-intervention.json');assert r['scan_mask']==g and g['stage']==MASK_STAGE and g['profile']=='CONTROL' and g['seed_stamp_ns']==seed
        wit=rows(p/'mask-cloud-witness.csv');assert sha(p/'mask-cloud-witness.csv')==g['cloud_witness_sha256'] and unique_inventory(wit)==expected
        assert csha(wit)==baseline['S1_postseed_cloud_rows_sha256'],'postseed scan changed vs S1'
        assert all(x['source_points']==x['kept_points'] and x['source_valid']==x['kept_valid'] and x['source_records_sha256']==x['selected_records_sha256'] and x['extra_anchor_count']=='0' for x in wit)
        wby={int(x['stamp_ns']):x for x in wit}
        inv=rows(p/'cloud-inventory.csv');assert sha(p/'cloud-inventory.csv')==r['cloud_inventory_sha256'] and unique_inventory(inv)==expected
        f=fixed_inputs(method,p,r);assert f==baseline[method],(profile,'non-map data/config differ from E3-A CONTROL',[k for k in f if f[k]!=baseline[method].get(k)])
        assert isinstance(r['returncode'],int)
        est={};unmatched=duplicate=invalid=0
        if method=='S4':
            assert r['native_map_sha256']==lock['native_files']['map.mm']['sha256']
            assert r['time_profile']=='header' and r['input_counts']['/benchmark/imu']==g['imu_raw_count'] and r['input_counts']['/benchmark/points']==len(expected)
            pt=rows(p/'point-times.csv');assert len(pt)==len(expected) and {int(x['stamp_ns']) for x in pt}==set(expected)
            for x in pt:
                w=wby[int(x['stamp_ns'])];assert (x['points'],x['min_offset_ns'],x['max_offset_ns'])==(w['kept_points'],w['raw_min_t'],w['raw_max_t'])
            env=read(p/'environment.json');call=[float(env['MOLA_INITIAL_'+a]) for a in ('X','Y','Z')]+Rotation.from_euler('ZYX',[float(env['MOLA_INITIAL_'+a]) for a in ('YAW','PITCH','ROLL')],degrees=True).as_quat().tolist()
            assert pose_close(call,s['pose_xyzw'])
            native=p/'native-tum.txt';state={}
            if native.exists():assert sha(native)==r['native_tum_sha256']
            raw,invalid=tum(native)
            for t,pose in raw:
                q=nearest(ts,t)
                if abs(q-t)>1_000_000:unmatched+=1;continue
                if q==seed:continue
                if q in est:duplicate+=1;continue
                est[q]=(pose,dict(header_gap_ns=abs(q-t)))
            resources=mola_resources(p)
        else:
            assert r['native_map_files']==lock['native_files']
            assert r['imu_rows_raw']==g['imu_raw_count']==m['counts']['/livox/imu'] and r['num_frames']==len(expected)
            for x in inv:
                t=int(x['stamp_ns']);w=wby[t]
                assert (x['raw_points'],x['min_offset_ns'],x['max_offset_ns'])==(w['kept_points'],w['raw_min_t'],w['raw_max_t'])
                assert x['converted_points']==w['kept_valid'] and int(x['normalized_ns'])==t+int(w['valid_min_t'])
            ext=np.asarray(r['nominal_T_lidar_imu']);ri=Rotation.from_quat(ext[3:]);rot=Rotation.from_quat(s['pose_xyzw'][3:])
            imu_pose=np.r_[np.asarray(s['pose_xyzw'][:3])+rot.apply(ext[:3]),(rot*ri).as_quat()]
            cmd=read(p/'command.json');i=cmd.index('--init-pose');assert pose_close(list(map(float,cmd[i+1:i+8])),imu_pose) and pose_close(r['init_pose_world_imu'],imu_pose) and cmd[cmd.index('--map')+1]=='/native'
            lookup={int(x['normalized_ns']):int(x['stamp_ns']) for x in inv};assert len(lookup)==len(inv)
            state={};framepath=p/'native/frames.csv';native=p/'native/traj_localization.txt'
            if framepath.exists():
                assert sha(framepath)==r['frames.csv_sha256']
                for x in rows(framepath):
                    t=int(x['stamp_ns']);assert t in lookup and t not in state;state[t]=x['state']
            if native.exists():assert sha(native)==r['traj_localization.txt_sha256']
            raw,invalid=tum(native)
            for t,pose in raw:
                if t not in lookup or t not in state or abs(lookup[t]-t)>1_000_000:unmatched+=1;continue
                q=lookup[t]
                if q==seed:continue
                if q in est:duplicate+=1;continue
                Rwl=Rotation.from_quat(pose[3:])*ri.inv()
                est[q]=(np.r_[pose[:3]-Rwl.apply(ext[:3]),Rwl.as_quat()],dict(header_gap_ns=abs(q-t),native_state=state[t]))
            resources=dict(user_cpu_s=r.get('user_cpu_s'),system_cpu_s=r.get('system_cpu_s'),wall_s=r.get('wall_s'),rss_hwm_kib=r.get('peak_rss_kib'))
        e={}
        for t,(pose,meta) in est.items():
            if t not in refs:unmatched+=1;continue
            k=error(pose,refs[t]);d=k['xyz_m'];angle=k['angle_deg']
            k['class']='correct' if d<=.15 and angle<=2 else ('danger' if d>.30 or angle>5 else 'intermediate')
            k.update(meta);e[t]=k
        err[profile]=e
        results[profile]=dict(map_variant=v,metrics=summarize(e,epochs),initial_capture=stable(e,epochs,seed),
            support_bins={mode:strata(e,epochs,cv[mode][profile]) for mode in cv},diagnostics=dict(receipt_sha256=sha(p/'receipt.json'),
            native_complete=r['complete'],returncode=r['returncode'],unmatched=unmatched,duplicate=duplicate,invalid=invalid,
            native_state_counts=dict(Counter(state.values())),**resources))
    for p in profiles[1:]:
        common=sorted(set(err['FULL'])&set(err[p]));paired[p]=dict(common=len(common),full=summarize(err['FULL'],common),subset=summarize(err[p],common))
    result=dict(stage=STAGE,dataset='D04',method=method,expected=len(epochs),profiles=list(profiles),results=results,full_common=paired,
        fixed_input_lock=baseline[method],native_map_lock_sha256=LOCK_SHA,coverage_receipt_sha256=sha(cov/'result.json'),coverage_csv_sha256=cr['per_scan_coverage_sha256'],
        formal_accuracy=False,promotion=False,rank_allowed=False,qualification='single D04 clip; native offline CPU tracks; only prior map varied; all prior inputs/config/seed verified; missing/LOST non-success retained; resources diagnostic not comparable online')
    out.mkdir(parents=True,exist_ok=True);(out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=['profile','stamp_ns','header_support_050','point_time_support_050','class','xyz_m','xy_m','z_m','angle_deg','header_gap_ns','native_state']);w.writeheader()
        for p in profiles:
            for t in epochs:w.writerow(dict(profile=p,stamp_ns=t,header_support_050=cv['HEADER_RIGID'][p][t],point_time_support_050=cv['POINT_TIME_INTERPOLATED'][p][t],**err[p].get(t,{'class':'missing'})))
    print(method,{p:[x['metrics']['matched'],x['metrics']['correct'],x['metrics']['danger'],x['diagnostics']['returncode']] for p,x in results.items()})

if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
