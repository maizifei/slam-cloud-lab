"""Reconstruct recorded M exactly, then add exact original G CDR once.
G-anchor / J050 differ ONLY by recorded map rows. No scoring or truth access.
"""
import sys,shutil,collections
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4v'))
import recorded_m as rm
from recorded_m import p,read,write,sha,I,L,G,A,M,hg
from decimal import Decimal
def contract():return read(H/'CONTRACT.json')
def plan(tapes,batch,shadow,previous):
    c=contract();z=rm.select(tapes,batch,shadow);old=read(previous/'arm/map-plan.json')
    assert z==old and sha(previous/'arm/map-plan.json')==c['map_plan_sha256']
    assert sha(batch/'report.json')==c['source_batch_report_sha256'] and sha(shadow/'report.json')==c['query_shadow_sha256']
    assert z['map_sha256']==c['source_map_sha256'] and z['clean_map_count']==c['map_count']
    q=read(tapes/'G-native/input.json');h=read(tapes/'H/input.json');m=read(previous/'arm/input.json')
    assert p.compact({**m,**q})==c['shared_fingerprints']
    assert all(h[k]==q[k]==m[k] for k in (I,L))
    assert q[G]['sha256']==c['gnss_cdr_sha256'] and q[G]['count']==c['gnss_count']
    return z
def prepare(tapes,batch,shadow,previous,out):
    import rosbag2_py as rb
    from sensor_msgs.msg import NavSatFix
    from rclpy.serialization import deserialize_message
    c=contract();z=plan(tapes,batch,shadow,previous);out.mkdir(parents=True)
    qg=read(tapes/'G-native/input.json');raw=list(p.rows(tapes/'G-native/bag'));assert p.fingerprint(raw)==qg
    grow=[x for x in raw if x[0]==G]
    gnss=[]
    for n,d,b in grow:
        m=deserialize_message(b,NavSatFix);t=p.epoch(b);assert m.header.frame_id=='gnss_antenna' and m.status.status==0 and m.position_covariance_type==2
        assert np.array_equal(np.array(m.position_covariance).reshape(3,3),np.diag(c['gnss_input_covariance_m2']))
        gnss.append(dict(source_ns=t,delivery_ns=d,lat_lon_h=[m.latitude,m.longitude,m.altitude]))
    rm.prepare(tapes,batch,shadow,out/'m-reconstruction')
    o=out/'M050';shutil.move(str(out/'m-reconstruction/arm'),str(o));(out/'m-reconstruction').rmdir()
    qm=read(o/'input.json');assert qm==read(previous/'arm/input.json') and p.fingerprint(p.rows(o/'bag'))==qm
    assert read(o/'map-plan.json')==z and sha(o/'core.yaml')==sha(previous/'arm/core.yaml')
    mraw=list(p.rows(o/'bag'));assert [r for r in mraw if r[0] in (I,L)]==[r for r in raw if r[0] in (I,L)]
    receipts={'M050':p.compact(qm)}
    for arm in ('G-anchor','J050'):
        d=out/arm;d.mkdir();cfg=yaml.safe_load((o/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        a.update(enable_gnss=True,enable_map=arm=='J050',map_recorded_prior_only=arm=='J050',map_anchor_mode='dataset_joint_diagnostic',joint_map_enu_mode='dataset_joint' if arm=='J050' else 'dataset_anchor_only',joint_georef_sha256=sha(H/'CONTRACT.json'),joint_gnss_tape_sha256=c['gnss_cdr_sha256'],output_dir='REPLAY_OUTPUT_DIR')
        assert a['gnss_quality_mode']=='off' # joint queue recovery+floor is a separate contract from native quality mode
        topics=(I,L,G,A,M) if arm=='J050' else (I,L,G,A)
        data=sorted([r for r in mraw+grow if r[0] in topics],key=lambda r:(r[1],topics.index(r[0])))
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(d/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'sensor_msgs/msg/NavSatFix' if n==G else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
        for n,t,b in data:w.write(n,b,t)
        del w
        assert list(p.rows(d/'bag'))==data
        q=p.fingerprint(data);assert all(p.compact(q)[k]==c['shared_fingerprints'][k] for k in topics)
        receipts[arm]=p.compact(q);write(d/'input.json',q);write(d/'map-plan.json',z);write(d/'common-input.json',p.compact({k:q[k] for k in (I,L)}))
        write(d/'source.json',dict(arm=arm,source_bootstrap=z['source_bootstrap'],map_rows=z['map_rows'] if arm=='J050' else [],gnss_rows=gnss))
        for k in ('plan.json','lio-roster.json','core.yaml'):shutil.copyfile(o/k,d/k)
        shutil.copyfile(H/'CONTRACT.json',d/'georef.json')
        (d/'adapter.yaml').write_text(yaml.safe_dump(cfg));(d/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==I else 100,reliability='reliable',durability='volatile') for k in topics}))
    for k in (I,L,G,A):assert receipts['G-anchor'][k]==receipts['J050'][k]
    assert receipts['M050'][M]==receipts['J050'][M]
    write(out/'prepare-report.json',dict(stage='Map-4W-locked-paired-tape',contract_sha256=sha(H/'CONTRACT.json'),bags=receipts,exact_previous_M_reconstruction=True,exact_shared_CDR=True,formal_accuracy=False,promotion=False))
def audit(o,out):
    sys.path.insert(0,str(H.parent/'map1c3b3'));import full as f
    sys.path.insert(0,str(H.parent/'map4s'));from georef import enu
    c=contract();d=o/'run';q=read(o/'input.json');summary=read(d/'adapter_summary.json');src=read(o/'source.json');z=read(o/'map-plan.json');arm=src['arm']
    if arm=='M050':rm.audit(o,out);return
    assert arm in ('G-anchor','J050') and p.fingerprint(p.rows(o/'bag'))==q
    dense=read(o/'dense-source.json') if (o/'dense-source.json').exists() else None
    assert all(p.compact(q)[k]==c['shared_fingerprints'][k] for k in q if not (dense and k==M))
    if dense:
        assert arm=='J050' and p.compact(q)[M]==dense['map_fingerprint'] and dense['source_map_sha256']==c['source_map_sha256'] and dense['shadow_sha256']==z['dense_feedback_shadow_sha256'] and dense['map_count']==z['clean_map_count']
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'] and f.s.nsrows(d/'gnss_received_ns.txt')==q[G]['header_ns']
    lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum');opt=f.traj(d/'hf_optimized.tum')
    roster=read(o/'lio-roster.json');assert len(lio)==q[L]['count']==summary['lio_received']==len(roster) and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6 and np.max(abs(lio[:,1:]-np.array([x['normalized_pose'] for x in roster])))<2e-9
    buf,mx=f.factor_audit(d,summary);T,accepted,events,stats=f.map_audit(o,summary,buf,src,z)
    lines=(d/'joint_enu_world.txt').read_text().splitlines();E=np.array([list(map(float,x.split())) for x in lines[1:]])
    assert E.shape==(4,4) and np.max(abs(E-T))<1e-8 and abs(float(lines[0])-stats['anchor_bound_state_s'])<1e-6
    assert read(d/'enu_origin.json')==c['origin_lat_lon_ellipsoid_h'] and summary['joint_bound'] and summary['joint_bind_count']==1 and not summary['heading_locked'] and not (d/'heading_alignment.txt').exists()
    assert summary['joint_pending_at_shutdown']==0 and summary['joint_shutdown_trace_ok']
    life=f.s.csvrows(d/'joint_gnss_lifecycle.csv');co=collections.Counter(x['event'] for x in life)
    inputs={'queue','recovery_wait','invalid_frame_status_pose_covariance','before_approval','outside_support','nonmonotonic','queue_full'}
    rejects={'expired','no_graph_or_state_bracket','terminal_pending','terminal_unbound'}
    assert set(co)<=inputs|rejects|{'bind','submit'} and co['bind']==1
    cb=lambda events:collections.Counter(int(x['source_ns']) for x in life if x['event'] in events)
    assert [int(x['source_ns']) for x in life if x['event'] in inputs]==q[G]['header_ns']
    assert cb({'queue'})==cb(rejects|{'submit'})
    assert cb({'before_approval'})==collections.Counter(x for x in q[G]['header_ns'] if x<=z['approval_ns'])
    nbad=sum(co[k] for k in inputs-{'queue','recovery_wait'});nproc=sum(co[k] for k in rejects)
    assert summary['gnss_seen']==q[G]['count']==co['queue']+co['recovery_wait']+nbad
    assert summary['gnss_waiting']==co['recovery_wait'] and summary['gnss_admitted']==co['queue']
    assert summary['joint_input_rejected']==nbad and summary['joint_process_rejected']==nproc and summary['gnss_rejected']==nbad+nproc
    assert summary['gnss_submitted']==summary['gnss_matched']==co['submit']==len(buf['GNSS_fixed'])
    assert summary['joint_terminal_rejected']==co['terminal_pending']+co['terminal_unbound']
    bind=next(i for i,x in enumerate(life) if x['event']=='bind');assert not any(x['event']=='submit' for x in life[:bind])
    sub=[x for x in life if x['event']=='submit'];f.epochs_match(buf['GNSS_fixed'],[round(int(x['source_ns'])/1e3) for x in sub])
    R=E[:3,:3];cov=R.T@np.diag(np.array(c['gnss_sigma_floor_m'])**2)@R;sig=np.sqrt(np.diag(cov)+np.abs(cov-np.diag(np.diag(cov))).sum(axis=1))
    assert np.linalg.eigvalsh(np.diag(sig*sig)-cov).min()>=-1e-12
    assert [x['source_ns'] for x in src['gnss_rows']]==q[G]['header_ns']
    pts=enu(np.array([x['lat_lon_h'] for x in src['gnss_rows']]),np.array(c['origin_lat_lon_ellipsoid_h']));sources=dict(zip(q[G]['header_ns'],pts));innov=[]
    for x in sub:
        t=int(x['source_ns']);ts=t*1e-9;age=float(x['state_s'])-ts
        assert .08-1e-6<=age<=.50+1e-6 and abs(float(x['graph_key_witness_s'])-ts)<=.0250001
        v,pred,s=([float(x[k+i]) for i in 'xyz'] for k in ('z','p','s'))
        assert np.max(abs(np.array(v)-R.T@(sources[t]-E[:3,3])))<1e-5 and np.max(abs(np.array(s)-sig))<1e-9
        innov.append(float(np.linalg.norm(np.array(v)-pred)))
    glob=f.traj(d/'traj_online.txt');f.verify_global(tr,glob,E);assert len(glob)==summary['global_samples'] and glob[-1,0]>=tr[-1,0]-.2
    updates=sum('HF_C3_UPDATE,' in l for l in (d/'hf.log').open(errors='replace'))
    gap=float(np.diff(tr[:,0]).max());span=float(tr[-1,0]-tr[0,0]);steps=np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1)
    report=dict(stage='Map-4W-dataset-joint',arm=arm,dense_map=bool(dense),dense_source=dense,contract_sha256=sha(H/'CONTRACT.json'),fingerprints=p.compact(q),map_count=len(accepted),map_events=events,map_stats=stats,actual_factors={k:len(v) for k,v in buf.items()},association_max_s=mx,GNSS_lifecycle=dict(co),GNSS_innovation_m=f.m.stats(innov),GNSS_submit_epochs_ns=[int(x['source_ns']) for x in sub],GNSS_sigma_world_m=sig.tolist(),T_map_world=T.tolist(),T_enu_world=E.tolist(),hf_samples=len(tr),hf_span_s=span,hf_max_output_gap_s=gap,hf_max_step_m=float(steps.max()),lio_pending=summary['lio_pending_at_shutdown'],optimization_updates=updates,optimized_states=len(opt),GNSS_preapproval_explicit_rejection=True,recorded_map_not_live=True,source_survey_gate_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print({k:v for k,v in report.items() if k!='GNSS_submit_epochs_ns'},flush=True)
    assert len(buf['LioAbsolute'])>0 and co['submit']>0 and updates>0 and (len(accepted)>0 if arm=='J050' else not accepted) and gap<=.2 and span>=read(o/'plan.json')['imu_span_s']-5
    assert co['nonmonotonic']==co['queue_full']==co['invalid_frame_status_pose_covariance']==0
if __name__=='__main__':
    mode,*v=sys.argv[1:];a=list(map(Path,v))
    if mode=='plan':print(plan(*a)['clean_map_count'])
    elif mode=='prepare':prepare(*a)
    elif mode=='audit':audit(*a)
    elif mode=='replay':hg.replay(*a)
    else:raise ValueError(mode)
