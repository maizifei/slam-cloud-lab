"""Independent D04 scan-gap recovery scoring; strict postseed epochs, no alignment."""
import csv,json,re,sys
from pathlib import Path
from decimal import Decimal
from collections import Counter
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2d2c_audit import read,rows,jsonrows,sha,unique_inventory,valid,error,summarize
from e06_b2e2a_seed import apply_pose
from e06_b2e2b_gap import PROFILES,E2C_PROFILES,FAMILIES,bounds,omitted

def pose_close(x,y):
    return np.linalg.norm(np.asarray(x[:3])-np.asarray(y[:3]))<1e-4 and (Rotation.from_quat(x[3:]).inv()*Rotation.from_quat(y[3:])).magnitude()<1e-4

def tum(p):
    bad=0;rr=[]
    if p.exists():
        for line in p.read_text().splitlines():
            if not line.strip() or line.lstrip().startswith('#'):continue
            try:
                f=line.split()
                assert len(f)==8
                t=int(Decimal(f[0])*1_000_000_000);v=np.array(list(map(float,f[1:])))
                assert valid(v)
                rr.append((t,v))
            except (AssertionError,ValueError,ArithmeticError):bad+=1
    return rr,bad

def stable(errors,epochs,seed):
    # Five successive correctly matched reference epochs, no >0.35s gaps.
    run=[];first=None;last=None
    for t in epochs:
        if errors.get(t,{}).get('class')!='correct':
            run=[];continue
        if run and t-run[-1]>350_000_000:run=[]
        run.append(t)
        if len(run)==5 and first is None:first=run[0];last=run[-1]
    return dict(stable_correct_epochs=5,max_reference_gap_s=.35,first_stable_start_s=(first-seed)/1e9 if first is not None else None,
                first_stable_confirmation_s=(last-seed)/1e9 if last is not None else None,captured=first is not None)

def main(method,ev,root,out,stage="E06-B2-E2-B"):
    profiles=FAMILIES[stage]
    assert method in ('S1','S4','S5')
    m=read(ev/'manifest.json');mh=sha(ev/'manifest.json')
    assert m['dataset']=='D04' and sha(ev/'reference.csv')==m['reference_sha256'] and sha(ev/'clouds.csv')==m['clouds_sha256']
    refs={int(x['stamp_ns']):np.array([float(x[k]) for k in ('x','y','z','qx','qy','qz','qw')]) for x in rows(ev/'reference.csv')}
    assert len(refs)==m['reference_rows'] and all(valid(x) for x in refs.values())
    clouds=unique_inventory(rows(ev/'clouds.csv'))
    seed=read(root/'CONTROL'/'source-seed.json')['stamp_ns']
    expected={t:b for t,b in clouds.items() if t>=seed};epochs=sorted(set(refs)&set(expected)-{seed})
    assert len(epochs)==432 and seed in refs
    errors={};details={};lock=None; raw_lock=None; retained_lock=None; splits={}
    for profile in profiles:
        p=root/profile;r=read(p/'receipt.json');s=read(p/'source-seed.json');z=read(p/'seed-intervention.json')
        assert sha(p/'source-seed.json')==m['seed_sha256']==r['seed_sha256']==z['source_seed_sha256']
        assert r['dataset']==m['dataset']==s['dataset'] and s['frame']=='map' and s['base_frame']=='livox_frame'
        assert r.get('manifest_sha256',r.get('source_manifest_sha256'))==mh and r.get('map_sha256',r.get('source_map_sha256'))==m['map_sha256']
        assert r.get('reference_access',r.get('reference_runtime_access')) is False and not r['formal_accuracy'] and not r['promotion']
        assert r['seed_stamp_ns']==s['stamp_ns']==z['seed_stamp_ns']==seed and z['seed_bag_ns']==s['bag_ns']
        assert r['seed_intervention']==z and z['profile']=='EXACT' and z['base_pose_xyzw']==s['pose_xyzw']
        applied=apply_pose(s['pose_xyzw'],'EXACT');assert pose_close(applied,z['applied_pose_xyzw'])
        assert z['map_translation_m']==[0.,0.,0.] and z['map_yaw_deg']==0
        assert r['map_unchanged']
        g=read(p/'gap-intervention.json');a,b=bounds(seed,profile)
        assert r['scan_gap']==g and g['stage']==stage and g['profile']==profile and g['seed_stamp_ns']==seed and (g['gap_start_ns'],g['gap_end_ns'])==(a,b)
        assert not g['formal_accuracy'] and not g['promotion']
        witness=rows(p/'gap-cloud-witness.csv')
        assert sha(p/'gap-cloud-witness.csv')==g['cloud_witness_sha256']
        original=clouds if method=='S1' else expected
        assert unique_inventory(witness)==original
        assert all(re.fullmatch('[0-9a-f]{64}',x['raw_cdr_sha256']) and int(x['forwarded'])==int(not omitted(int(x['stamp_ns']),seed,profile)) for x in witness)
        forwarded={t:q for t,q in original.items() if not omitted(t,seed,profile)}
        retained={t:q for t,q in expected.items() if not omitted(t,seed,profile)}
        assert (g['cloud_source_count'],g['cloud_forwarded_count'],g['cloud_dropped_count'])==(len(original),len(forwarded),len(original)-len(forwarded))
        assert re.fullmatch('[0-9a-f]{64}',g['imu_raw_stream_sha256']) and g['imu_raw_count']>0
        raw=(g['imu_raw_count'],g['imu_raw_stream_sha256'],[(x['stamp_ns'],x['bag_ns'],x['raw_cdr_sha256']) for x in witness])
        if raw_lock is None:raw_lock=raw
        else:assert raw_lock==raw,(profile,'raw sensor stream changed')
        gap_outputs=0
        est={};unmatched=duplicate=invalid=0;extra={};native_returncode=r.get('returncode')
        if method=='S1':
            assert r['method']=='NDT_OMP' and r['external_odom'] and r['seed_sent']==1 and r['seed_ack'] and r['seed_anchor_tf']
            sends=rows(p/'cloud-sends.csv');sent={int(x['stamp_ns']):x for x in sends};assert unique_inventory(sends)==forwarded and r["sent_clouds"]==len(forwarded)
            assert {t for t,x in sent.items() if x['seed_admitted']=='1'}==set(retained)
            assert r['sent_imu']==g['imu_raw_count']==m['counts']['/livox/imu'] and r['tf_emitted']==r['odom_expected']==r['odom_available']==len(expected)
            trace=jsonrows(p/'poses.jsonl')
            assert any(x['seed_ack_phase'] and x['stamp_ns']==seed and pose_close(x['pose'],applied) for x in trace),'native seed ACK mismatch'
            for x in trace:
                if x['seed_ack_phase'] or x['stamp_ns']==seed:continue
                t=x['stamp_ns'];v=np.array(x['pose'])
                if x['frame']!='map' or t not in expected:unmatched+=1;continue
                if t not in retained:gap_outputs+=1;continue
                if not valid(v):invalid+=1;continue
                if t in est:duplicate+=1;continue
                est[t]=(v,dict(send_to_output_ms=(x['recv_mono_ns']-int(sent[t]['sent_mono_ns']))/1e6))
            fixed={'binary':r['binary_sha256'],'params':sha(p/'params.yaml'),'lio_receipt':r['lio_receipt_sha256'],'lio_pose':r['lio_pose_sha256'],'tf_plan':sha(p/'tf-plan.jsonl')}
            extra=dict(track='ROS2 1x external frozen causal LIO',rss_kib=r.get('rss_hwm_kib'),native_odom_seed_attempts=r.get('native_odom_seed_attempts',0),native_reinit_requests=r.get('reinit_true_events',0),playback_wall_s=r.get('playback_wall_s'))
        else:
            inv=rows(p/'cloud-inventory.csv');assert sha(p/'cloud-inventory.csv')==r['cloud_inventory_sha256'] and unique_inventory(inv)==retained
            assert native_returncode is not None
            if method=='S4':
                assert r['input_counts']['/benchmark/imu']==g['imu_raw_count'] and r['input_counts']['/benchmark/points']==len(retained)
                assert r['time_profile']=='header';env=read(p/'environment.json')
                ypr=[float(env['MOLA_INITIAL_'+x]) for x in ('YAW','PITCH','ROLL')]
                call=[float(env['MOLA_INITIAL_'+x]) for x in ('X','Y','Z')]+Rotation.from_euler('ZYX',ypr,degrees=True).as_quat().tolist()
                assert pose_close(call,applied)
                immutable_env={k:v for k,v in env.items() if k not in ['MOLA_INITIAL_'+x for x in ('X','Y','Z','YAW','PITCH','ROLL')]}
                fixed={'binary':r['native_binary_sha256'],'native_map':r['native_map_sha256'],'pipeline':r['pipeline_sha256'],'state':r['state_config_sha256'],'env_nonseed':immutable_env}
                native=p/'native-tum.txt'
                if native.exists():assert sha(native)==r['native_tum_sha256']
                raw,invalid=tum(native);ts=np.array(sorted(expected),dtype=np.int64)
                for t,v in raw:
                    i=int(np.searchsorted(ts,t));q=int(ts[min((j for j in (i-1,i) if 0<=j<len(ts)),key=lambda j:abs(int(ts[j])-t))])
                    if abs(q-t)>1_000_000:unmatched+=1;continue
                    if q==seed:continue
                    if q not in retained:gap_outputs+=1;continue
                    if q in est:duplicate+=1;continue
                    est[q]=(v,dict(header_gap_ns=abs(q-t)))
                extra=dict(track='native CPU offline MOLA CLI')
            else:
                assert r['imu_rows_raw']==g['imu_raw_count']==m['counts']['/livox/imu'] and r['num_frames']==len(retained)
                inv_lock={int(x['stamp_ns']):x for x in inv}
                if retained_lock is None:retained_lock=inv_lock
                else:assert all(retained_lock[t]==x for t,x in inv_lock.items()),(profile,'retained converted cloud differs')
                ext=np.asarray(r['nominal_T_lidar_imu']);rot=Rotation.from_quat(applied[3:]);ri=Rotation.from_quat(ext[3:])
                applied_imu=np.r_[np.asarray(applied[:3])+rot.apply(ext[:3]),(rot*ri).as_quat()]
                cmd=read(p/'command.json');i=cmd.index('--init-pose');assert pose_close(list(map(float,cmd[i+1:i+8])),applied_imu) and pose_close(r['init_pose_world_imu'],applied_imu)
                lookup={int(x['normalized_ns']):int(x['stamp_ns']) for x in inv};assert len(lookup)==len(inv)
                fixed={'binary':r['native_binary_sha256'],'native_map_files':r['native_map_files'],'converter':r['converter_sha256'],'imu':r['imu_sha256'],'config':{f.name:sha(f) for f in (p/'config').glob('*.json')}}
                state={};framepath=p/'native/frames.csv';native=p/'native/traj_localization.txt'
                if framepath.exists():
                    assert sha(framepath)==r['frames.csv_sha256']
                    for x in rows(framepath):
                        t=int(x['stamp_ns']);assert t in lookup and t not in state
                        state[t]=x['state']
                if native.exists():assert sha(native)==r['traj_localization.txt_sha256']
                raw,invalid=tum(native)
                for t,v in raw:
                    if t not in lookup or t not in state or abs(lookup[t]-t)>1_000_000:unmatched+=1;continue
                    q=lookup[t]
                    if q==seed:continue
                    if q not in retained:gap_outputs+=1;continue
                    if q in est:duplicate+=1;continue
                    Rwl=Rotation.from_quat(v[3:])*ri.inv()
                    est[q]=(np.r_[v[:3]-Rwl.apply(ext[:3]),Rwl.as_quat()],dict(header_gap_ns=abs(q-t),native_state=state[t]))
                extra=dict(track='native CPU offline GLIM',native_state_counts=dict(Counter(state.values())),rss_kib=r.get('peak_rss_kib'),wall_s=r.get('wall_s'))
        if lock is None:lock=fixed
        else:assert fixed==lock,(profile,'non-seed input/config differs')
        e={}
        for t in epochs:
            if t not in est:continue
            v,meta=est[t];k=error(v,refs[t]);d=k['xyz_m'];angle=k['angle_deg']
            k['class']='correct' if d<=.15 and angle<=2 else ('danger' if d>.30 or angle>5 else 'intermediate')
            k.update(meta);e[t]=k
        pre=[t for t in epochs if t<a];planned=[t for t in epochs if a<=t<b];post=[t for t in epochs if t>=b]
        # Partition disjointness and exact expected reference population: prevents a
        # pose error variable from ever silently corrupting a gap interval.
        assert pre+planned+post==epochs and set(planned)=={t for t in epochs if omitted(t,seed,profile)}
        assert pre and post and len(pre)+len(post)==len(epochs)-len(planned)
        resume=min(t for t in retained if t>=b)
        recovery=stable(e,post,resume)
        recovery.update(resume_cloud_ns=resume,planned_end_to_resume_s=(resume-b)/1e9,
            pre_gap_stable_last_5s=stable(e,[t for t in pre if t>=a-5_000_000_000],a-5_000_000_000)['captured'],
            last_pre_gap_reference_correct=bool(pre and e.get(pre[-1],{}).get('class')=='correct'),
            control_virtual_gap=profile=='CONTROL')
        splits[profile]=dict(scan_gap=g,gap_output_count=gap_outputs,recovery=recovery,
            retained_metrics=summarize(e,pre+post),pre_gap=summarize(e,pre),planned_gap=summarize(e,planned),post_gap=summarize(e,post),
            post_first_5s=summarize(e,[t for t in post if t<resume+5_000_000_000]),
            post_first_10s=summarize(e,[t for t in post if t<resume+10_000_000_000]))
        errors[profile]=e;details[profile]=dict(receipt_sha256=sha(p/'receipt.json'),source_seed_verified=True,seed_injection_verified=True,native_complete=r['complete'],native_returncode=native_returncode,unmatched=unmatched,duplicate=duplicate,invalid=invalid,**extra)
        if method=='S1':assert r['complete'],'incomplete sensor transport'
    results={k:dict(metrics=summarize(v,epochs),initial_capture=stable(v,epochs,seed),diagnostics=details[k],**splits[k]) for k,v in errors.items()}
    paired={}
    for k,v in errors.items():
        if k=='CONTROL':continue
        common=sorted(set(errors['CONTROL'])&set(v))
        a,b=bounds(seed,k);post=[t for t in common if t>=b];post_expected=[t for t in epochs if t>=b]
        resume=splits[k]['recovery']['resume_cloud_ns'];ctl=errors['CONTROL']
        pre_expected=[t for t in epochs if a-5_000_000_000<=t<a]
        post5=[t for t in post_expected if t<resume+5_000_000_000]
        post10=[t for t in post_expected if t<resume+10_000_000_000]
        paired[k]=dict(common=len(common),control=summarize(errors['CONTROL'],common),interrupted=summarize(v,common),post_common=len(post),control_post=summarize(errors['CONTROL'],post),interrupted_post=summarize(v,post),control_post_expected=summarize(ctl,post_expected),interrupted_post_expected=summarize(v,post_expected),
            control_recovery_virtual=stable(ctl,post_expected,resume),control_pre_stable=stable(ctl,pre_expected,a-5_000_000_000)['captured'],
            control_first_5s=summarize(ctl,post5),interrupted_first_5s=summarize(v,post5),control_first_10s=summarize(ctl,post10),interrupted_first_10s=summarize(v,post10))
    result=dict(stage=stage,dataset='D04',method=method,profiles=list(profiles),expected=len(epochs),seed_excluded=True,results=results,control_common=paired,fixed_input_lock=lock,formal_accuracy=False,promotion=False,rank_allowed=False,qualification='scan-only input outage on one D04 clip; S1 uses external LIO from unmasked original stream, unlike native MOLA/GLIM; separate tracks, not a physical whole-sensor outage or formal qualification; no GT in runtime')
    out.mkdir(parents=True,exist_ok=True);(out/'result.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    columns=['profile','stamp_ns','segment','planned_drop','class','xyz_m','xy_m','z_m','angle_deg','send_to_output_ms','header_gap_ns','native_state']
    with (out/'per-epoch.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=columns);w.writeheader()
        for k,v in errors.items():
            for t in epochs:
                a,b=bounds(seed,k);w.writerow(dict(profile=k,stamp_ns=t,segment='pre' if t<a else 'gap' if t<b else 'post',planned_drop=int(a<=t<b),**v.get(t,{'class':'missing'})))
    print(method,{k:[v['metrics']['matched'],v['metrics']['correct'],v['metrics']['danger'],v['recovery']['first_stable_confirmation_s']] for k,v in results.items()})
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:5]),stage=sys.argv[5] if len(sys.argv)>5 else 'E06-B2-E2-B')
