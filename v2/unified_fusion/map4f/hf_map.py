"""Actual paired H/M candidate mechanism using B1 raw tape + B2 native observations.
No GNSS or reference trajectory. One declared known seed; conservative tail/time
screen in addition to existing guard; provisional 0.5 m / 0.2 rad covariance."""
import collections,csv,json,shutil,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
from hf_native import h
p=h.p
IMU,LIO,MAP,ANCHOR,GNSS=p.IMU,p.LIO,p.MAP,p.ANCHOR,p.GNSS
def select(native,b2,catalog):
    rep=h.read(b2/'report.json');a=h.read(b2/'fixed-binding.json');seed=h.read(catalog/'seed.json')
    assert rep['stage']=='Map-4-B2' and rep['dataset']=='D03' and rep['map_case']=='normal-priority-26' and rep['no_reference_trajectory_access'] and not rep['hf_factor_admission']
    assert rep['source_roster_sha256']==h.sha(native/'native-body-roster.json') and seed['stamp_ns']==a['seed_ns']
    imu,lio,z=h.plan('D03',native);valid={x['stamp_ns'] for x in lio}
    # Approval follows actual IMU event by 300 ms after original seed availability.
    # Header epoch and bag delivery are distinct and never rewritten.
    boot=int(seed['stamp_ns'])
    candidates=[x for x in imu if int(x['stamp_ns'])>=boot+300_000_000 and int(x['bag_ns'])>=int(seed['bag_ns'])+200_000_000]
    assert candidates
    ap=int(candidates[0]['stamp_ns']);delivery=int(candidates[0]['bag_ns'])
    assert 100_000_000<=ap-boot<=2_000_000_000
    M=h.p.read(catalog/'seed.json');T=np.eye(4);T[:3,3]=M['pose_xyzw'][:3];T[:3,:3]=Rotation.from_quat(M['pose_xyzw'][3:]).as_matrix()
    anchor=T@np.linalg.inv(np.array(a['T_imu_lidar_nominal']))
    chosen=[];why=collections.Counter()
    for x in map(json.loads,(b2/'rows.jsonl').open()):
        if not x['attempted'] or x['causal']['status']!='accepted':continue
        t=x['stamp_ns'];d=x['delivery_bag_ns'];reason='selected'
        if x['tail_fraction']>.2:reason='tail_gt_20pct'
        elif t not in valid:reason='not_in_common_lio_tape'
        elif t<=ap or d<=delivery:reason='before_anchor_approval'
        elif not 0<=d-t<=400_000_000:reason='delivery_age_gt_400ms_or_negative'
        elif t+100_000_000>z['raw_imu_last_ns'] or d>int(imu[-1]['bag_ns']):reason='no_real_terminal_imu'
        else:
            T=np.array(x['causal']['T_map_imu'])
            assert T.shape==(4,4) and np.isfinite(T).all() and abs(np.linalg.det(T[:3,:3])-1)<1e-7
            chosen.append(dict(source_ns=t,delivery_ns=d,original_seq=x['original_seq'],body_sha256=x['body_sha256'],
                T_map_imu=T.tolist(),record=dict(measurement=dict(position_m=T[:3,3].tolist(),orientation_xyzw=Rotation.from_matrix(T[:3,:3]).as_quat().tolist()))))
        why[reason]+=1
    assert len(chosen)>=3 and len({x['original_seq'] for x in chosen})==len(chosen)
    assert [x['source_ns'] for x in chosen]==sorted(set(x['source_ns'] for x in chosen))
    assert [x['delivery_ns'] for x in chosen]==sorted(set(x['delivery_ns'] for x in chosen))
    return dict(bootstrap_ns=boot,approval_ns=ap,approval_delivery_ns=delivery,clean_map_count=len(chosen),dispositions=dict(why),
      source_bootstrap=dict(T_map_imu_at_bootstrap=anchor.tolist(),anchor_b1_report_sha256=h.sha(b2/'report.json')),
      map_sha256=rep['map_sha256'],map_rows=chosen,seed_id='seed:'+str(boot),
      validation_ids=['native:'+str(x['original_seq'])+':'+x['body_sha256'] for x in chosen],
      diagnostic_only=True,formal_accuracy=False,promotion=False)
def prepare(arm,native,b2,catalog,template,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    # Reuse unchanged H3 serialization. Only M has added absolute observations.
    h.prepare('D03',native,template,out);q=h.read(out/'input.json')
    z=select(native,b2,catalog);h.write(out/'map-plan.json',z)
    h.write(out/'common-input.json',p.compact(q))
    if arm=='H':return
    cfg=yaml.safe_load((out/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    a.update(enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,map_anchor_mode='dataset_diagnostic',
        map_b1_report_sha256=z['source_bootstrap']['anchor_b1_report_sha256'],map_anchor_asset_sha256=z['map_sha256'],
        map_anchor_boot_ns=z['bootstrap_ns'],map_anchor_approval_ns=z['approval_ns'],
        map_anchor_seed_id=z['seed_id'],map_anchor_validation_ids=z['validation_ids'])
    assert a['enable_gnss'] is False and a['joint_map_enu_mode']=='off'
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    def odom(t,T,cov):
        m=Odometry();m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9;m.header.frame_id='prior_map';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
        m.pose.covariance=cov;v=serialize_message(m);assert deserialize_message(v,Odometry)==m and p.epoch(v)==t;return v
    cov=[0.]*36
    for i in range(6):cov[7*i]=.25 if i<3 else .04
    data=list(p.rows(out/'bag'));shutil.rmtree(out/'bag')
    data.append((ANCHOR,z['approval_delivery_ns'],odom(z['bootstrap_ns'],np.array(z['source_bootstrap']['T_map_imu_at_bootstrap']),[0.]*36)))
    for x in z['map_rows']:data.append((MAP,x['delivery_ns'],odom(x['source_ns'],np.array(x['T_map_imu']),cov)))
    data.sort(key=lambda x:(x[1],(IMU,LIO,ANCHOR,MAP).index(x[0])))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n in (IMU,LIO,ANCHOR,MAP):
        w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==IMU else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for n,t,v in data:w.write(n,v,t)
    del w
    assert list(p.rows(out/'bag'))==data
    Q=p.fingerprint(data);assert all(Q[k]==q[k] for k in q)
    h.write(out/'input.json',Q);h.write(out/'source.json',dict(arm='M050',source_bootstrap=z['source_bootstrap'],map_rows=z['map_rows']))
    (out/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in Q}))
def audit(arm,out):
    if arm=='H':
        h.audit(out);r=h.read(out/'H0-report.json');r.update(stage='Map-4-M0-H',same_candidate_adapter=True);h.write(out/'M0-report.json',r);return
    f=h.native();d=out/'run';q=h.read(out/'input.json');s=h.read(d/'adapter_summary.json');src=h.read(out/'source.json');P=h.read(out/'map-plan.json')
    assert p.fingerprint(p.rows(out/'bag'))==q and p.compact({k:q[k] for k in (IMU,LIO)})==h.read(out/'common-input.json')
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns'] and not (d/'gnss_received_ns.txt').exists()
    assert all(s.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown')) and not s['heading_locked']
    lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum')
    assert len(lio)==q[LIO]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    buf,mx=f.factor_audit(d,s);assert len(buf['GNSS_fixed'])==0 and len(buf['LioAbsolute'])>0 and s['lio_pending_at_shutdown']==0
    A,accepted,events,stats=f.map_audit(out,s,buf,src,P)
    r=dict(stage='Map-4-M0-M',map_factors=len(buf['MapAbsolute']),lio_factors=len(buf['LioAbsolute']),gnss_factors=0,
      graph_association_max_s=mx,map_events=events,map_stats=stats,anchor_T_map_hf_world=A.tolist(),
      hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),hf_max_output_gap_s=float(np.diff(tr[:,0]).max()),
      hf_max_position_step_m=float(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1).max()),
      core_sha256=h.sha(out/'core.yaml'),provisional_sigma_pos_m=.5,provisional_sigma_rot_rad=.2,formal_accuracy=False,promotion=False)
    h.write(out/'M0-report.json',r);print(r,flush=True);assert len(accepted)>0
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='plan':print(json.dumps(select(*map(Path,a)),indent=2))
    elif mode=='prepare':prepare(a[0],*map(Path,a[1:]))
    elif mode=='replay':h.replay(Path(a[0]))
    elif mode=='audit':audit(a[0],Path(a[1]))
