"""Actual diagnostic M from source-only GNSS batch map and sparse query guard.
No query survey. Recorded observation scheduling, NOT live matcher timing.
Keep native H bytes and core. Seed from fourth *past* independent split-pass
registration; previous three are validation IDs, no later observations used.
"""
import sys,shutil,hashlib
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4t'));import hg
from hg import p,read,write,sha,I,L,G
A,M=p.ANCHOR,p.MAP
def select(tapes,batch,shadow):
    h=tapes/'H';q=read(h/'input.json');prep=read(tapes/'prepare-report.json');c=read(batch/'report.json');s=read(shadow/'report.json')
    assert prep['shared_imu_lio_exact'] and p.compact(q)==prep['bags']['H'] and set(q)=={I,L}
    assert c['mode']=='gnss' and c['survey_gate_only'] and c['heldout_never_fit'] and not c['survey_fit_used_for_optimizer'] and not c['query_data_used']
    assert s['mode']=='gnss' and s['map_sha256']==c['map_sha256']==sha(batch/'map.pcd') and s['source_report_sha256']==sha(batch/'report.json')
    assert s['no_query_survey'] and s['causal_seed'] and s['unchanged_matcher_thresholds'] and s['causal_accumulation']
    assert s['query_manifest_sha256']==prep['plan']['tape_manifest_sha256']
    im=np.array(q[I]['header_ns'],np.int64);lio=set(q[L]['header_ns'])
    rows=[r for r in s['accumulation']['1']['rows'] if r['accepted'] and r['independent_split_pass'] and r['source_ns'] in lio]
    assert len(rows)>=7 and [r['source_ns'] for r in rows]==sorted(set(r['source_ns'] for r in rows))
    boot=rows[3]['source_ns'];approval=int(im[np.searchsorted(im,boot+300_000_000)])
    assert 300_000_000<=approval-boot<=400_000_000
    out=[]
    for r in rows[4:]:
        t=r['source_ns'];d=int(im[np.searchsorted(im,t+200_000_000)])
        assert t>approval and 200_000_000<=d-t<=250_000_000 and t+100_000_000<im[-1]
        T=np.array(r['T_map_imu']);assert T.shape==(4,4) and np.isfinite(T).all() and abs(np.linalg.det(T[:3,:3])-1)<1e-7
        out.append(dict(source_ns=t,delivery_ns=d,T_map_imu=T.tolist(),record=dict(measurement=dict(position_m=T[:3,3].tolist(),orientation_xyzw=Rotation.from_matrix(T[:3,:3]).as_quat().tolist()))))
    assert len(out)>=3
    return dict(bootstrap_ns=boot,approval_ns=approval,approval_delivery_ns=approval,clean_map_count=len(out),map_sha256=c['map_sha256'],source_bootstrap=dict(T_map_imu_at_bootstrap=rows[3]['T_map_imu'],anchor_b1_report_sha256=sha(shadow/'report.json')),map_rows=out,seed_id='seed:'+str(boot),validation_ids=['split:'+str(r['source_ns']) for r in rows[:3]],validation_source_ns=[r['source_ns'] for r in rows[:3]],source_survey_gate_only=True,query_seed_diagnostic=True,recorded_schedule_not_live=True,formal_accuracy=False,promotion=False)
def prepare(tapes,batch,shadow,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    z=select(tapes,batch,shadow);h=tapes/'H';q=read(h/'input.json')
    assert p.fingerprint(p.rows(h/'bag'))==q
    out.mkdir(parents=True,exist_ok=False);shutil.move(str(h),str(out/'arm'));o=out/'arm'
    write(o/'map-plan.json',z);write(o/'common-input.json',p.compact(q))
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert not a['enable_gnss'] and not a['enable_map'] and a['joint_map_enu_mode']=='off'
    a.update(enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,map_anchor_mode='dataset_diagnostic',map_b1_report_sha256=z['source_bootstrap']['anchor_b1_report_sha256'],map_anchor_asset_sha256=z['map_sha256'],map_anchor_boot_ns=z['bootstrap_ns'],map_anchor_approval_ns=z['approval_ns'],map_anchor_seed_id=z['seed_id'],map_anchor_validation_ids=z['validation_ids'])
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));assert sha(o/'core.yaml')==read(tapes/'prepare-report.json')['core_sha256']
    def odom(t,T,cov):
        m=Odometry();hg.stamp(m,t);m.header.frame_id='prior_map';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
        m.pose.covariance=cov;b=serialize_message(m);assert deserialize_message(b,Odometry)==m and p.epoch(b)==t;return b
    cov=[0.]*36
    for j in range(6):cov[7*j]=.25 if j<3 else .04
    data=list(p.rows(o/'bag'));shutil.rmtree(o/'bag')
    data.append((A,z['approval_delivery_ns'],odom(z['bootstrap_ns'],np.array(z['source_bootstrap']['T_map_imu_at_bootstrap']),[0.]*36)))
    for r in z['map_rows']:data.append((M,r['delivery_ns'],odom(r['source_ns'],np.array(r['T_map_imu']),cov)))
    topics=(I,L,A,M);data.sort(key=lambda r:(r[1],topics.index(r[0])))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for k in topics:w.create_topic(rb.TopicMetadata(id=0,name=k,type='sensor_msgs/msg/Imu' if k==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for k,d,b in data:w.write(k,b,d)
    del w
    assert list(p.rows(o/'bag'))==data
    Q=p.fingerprint(data);assert all(Q[k]==q[k] for k in q)
    write(o/'input.json',Q);write(o/'source.json',dict(arm='M050',source_bootstrap=z['source_bootstrap'],map_rows=z['map_rows']))
    (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==I else 100,reliability='reliable',durability='volatile') for k in Q}))
def audit(o,out):
    sys.path.insert(0,str(H.parent/'map1c3b3'));import full as f
    d=o/'run';q=read(o/'input.json');summary=read(d/'adapter_summary.json');src=read(o/'source.json');z=read(o/'map-plan.json')
    assert p.fingerprint(p.rows(o/'bag'))==q and p.compact({k:q[k] for k in (I,L)})==read(o/'common-input.json')
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'] and not (d/'gnss_received_ns.txt').exists()
    assert all(summary.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown')) and not summary['heading_locked']
    lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum');opt=f.traj(d/'hf_optimized.tum')
    roster=read(o/'lio-roster.json');assert len(lio)==q[L]['count']==summary['lio_received']==len(roster) and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6 and np.max(abs(lio[:,1:]-np.array([x['normalized_pose'] for x in roster])))<2e-9
    buf,mx=f.factor_audit(d,summary);T,accepted,events,stats=f.map_audit(o,summary,buf,src,z)
    updates=sum('HF_C3_UPDATE,' in l for l in (d/'hf.log').open(errors='replace'))
    r=dict(stage='Map-4V-M-recorded',source_map_sha256=z['map_sha256'],common_input=read(o/'common-input.json'),map_observations=z['clean_map_count'],map_factors=len(buf['MapAbsolute']),lio_factors=len(buf['LioAbsolute']),gnss_factors=len(buf['GNSS_fixed']),lio_pending=summary['lio_pending_at_shutdown'],optimization_updates=updates,optimized_states=len(opt),association_max_s=mx,map_events=events,map_stats=stats,anchor_T_map_hf_world=T.tolist(),hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),hf_max_output_gap_s=float(np.diff(tr[:,0]).max()),hf_max_position_step_m=float(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1).max()),recorded_schedule_not_live=True,source_survey_gate_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',r);print(r,flush=True)
    assert len(accepted)>0 and len(buf['LioAbsolute'])>0 and not buf['GNSS_fixed'] and updates>0 and r['hf_span_s']>=read(o/'plan.json')['imu_span_s']-5 and r['hf_max_output_gap_s']<=.2
if __name__=='__main__':
    mode,*a=sys.argv[1:];P=list(map(Path,a))
    if mode=='plan':write(P[-1],select(*P[:-1]))
    elif mode=='prepare':prepare(*P)
    elif mode=='replay':hg.replay(*P)
    elif mode=='audit':audit(*P)
    else:raise ValueError(mode)
