"""Run frozen online producer and HF on exactly the warmup control tape.
Only a geometry-validated single diagnostic anchor is added; no reference track."""
import collections,json,shutil,sys
from pathlib import Path
import numpy as np,yaml
from h_tape import verify,writebag,sha,h,p
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4k'))
import live
IMU,LIO,ANCHOR,SCAN=live.IMU,live.LIO,live.ANCHOR,live.SCAN
def prepare(root,native,asset,boot,o):
    from sensor_msgs.msg import PointCloud2,PointField
    from rclpy.serialization import serialize_message,deserialize_message
    z=verify(root);base=root/'warmup';q=h.read(base/'input.json');data=list(p.rows(base/'bag'));raw=data.copy()
    source=h.read(base/'source-plan.json');rep=h.read(boot/'report.json');b=h.read(boot/'anchor.json')
    assert rep['bootstrap_qualified'] and rep['anchor']==b and rep['reference_trajectory_absent'] and rep['source_roster_sha256']==sha(native/'native-body-roster.json')
    assert rep['map_sha256']==sha(asset/'map.pcd')
    # Verify exact LIO pose and delivery roster from the instrumented trace.
    low={r['stamp_ns']:r for r in h.read(base/'lio-roster.json')}
    liodelivery={p.epoch(v):d for n,d,v in raw if n==LIO}
    boot_ns=b['bootstrap_ns'];assert boot_ns in low
    t,d=next((p.epoch(v),d) for n,d,v in raw if n==IMU and p.epoch(v)>=boot_ns+300_000_000 and d>=b['earliest_approval_delivery_ns'])
    assert 100_000_000<=t-boot_ns<=2_000_000_000
    P=dict(bootstrap_ns=boot_ns,approval_ns=t,approval_delivery_ns=d,source_bootstrap=dict(T_map_imu_at_bootstrap=b['T_map_imu_at_bootstrap'],anchor_b1_report_sha256=sha(boot/'report.json')),
        map_sha256=rep['map_sha256'],seed_id='known-diagnostic:'+str(boot_ns),validation_ids=b['validation_ids'])
    data.append((ANCHOR,d,serialize_message(live.odom(boot_ns,np.array(b['T_map_imu_at_bootstrap']),True))))
    roster=[];why=collections.Counter()
    for r in h.read(native/'native-body-roster.json'):
        s=r['stamp_ns'];reason=r['reason']
        if reason!='qualified':why[reason]+=1;continue
        assert r['same_epoch_causal_ros_pair'] and r['published_world_xyz_byte_equal']
        if s<=t:reason='before_approval'
        elif s not in low:reason='not_in_common_LIO'
        else:
            assert low[s]['raw_pose']==r['raw_pose']
            release=max(liodelivery[s],r['source_release_ns'])
            if release<=d or not 0<=release-s<=400_000_000:reason='source_release_age_or_approval'
            elif s+100_000_000>source['raw_imu_last_ns'] or release>raw[-1][1]:reason='terminal'
            else:
                body=native/'native_trace'/f"body-{r['index']}.xyz";assert sha(body)==r['native_body_sha256']
                xyz=np.fromfile(body,dtype='<f4').reshape(-1,3);assert len(xyz)==r['points'] and np.isfinite(xyz).all()
                msg=PointCloud2();live.stamp(msg,s);msg.header.frame_id='imu';msg.height=1;msg.width=len(xyz)
                msg.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
                msg.point_step=12;msg.row_step=12*msg.width;msg.is_bigendian=False;msg.is_dense=True;msg.data=xyz.tobytes()
                v=serialize_message(msg);assert bytes(deserialize_message(v,PointCloud2).data)==xyz.tobytes()
                roster.append(dict(source_ns=s,release_ns=release,lio_delivery_ns=liodelivery[s],scan_sha256=r['native_body_sha256'],xyz_sha256=live.sha(xyz.tobytes()),point_count=len(xyz),
                    original_seq=r['original_seq'],tail_fraction=r['tail_fraction']))
                data.append((SCAN,release,v));reason='selected'
        why[reason]+=1
    assert len(roster)>10 and all(a['source_ns']<b['source_ns'] and a['release_ns']<=b['release_ns'] for a,b in zip(roster,roster[1:]))
    pri={IMU:0,LIO:1,ANCHOR:2,SCAN:3};data.sort(key=lambda x:(x[1],pri[x[0]]))
    assert [x for x in data if x[0] in (IMU,LIO)]==raw
    o.mkdir(parents=True);writebag(data,o/'bag',live.SPECS)
    Q=p.fingerprint(data);assert all(Q[k]==q[k] for k in q)
    for k in ('core.yaml','lio-roster.json','source-plan.json'):shutil.copyfile(base/k,o/k)
    shutil.copyfile(root/'shared-tape.json',o/'shared-tape.json')
    h.write(o/'bag-input.json',Q);h.write(o/'common-input.json',z['warmup']);h.write(o/'roster.json',roster);h.write(o/'anchor-plan.json',P);h.write(o/'fixed-binding.json',dict(T_map_lio=b['T_map_lio']))
    cfg=yaml.safe_load((base/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    a.update(enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,map_anchor_mode='dataset_diagnostic',map_b1_report_sha256=P['source_bootstrap']['anchor_b1_report_sha256'],
        map_anchor_asset_sha256=P['map_sha256'],map_anchor_boot_ns=P['bootstrap_ns'],map_anchor_approval_ns=P['approval_ns'],map_anchor_seed_id=P['seed_id'],map_anchor_validation_ids=P['validation_ids'],output_dir=str((o/'run').resolve()))
    assert a['enable_gnss'] is False and a['joint_map_enu_mode']=='off'
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));(o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in live.SPECS}))
    shutil.copyfile(asset/'map.pcd',o/'map.pcd');(o/'map.pcd').chmod(0o444)
    h.write(o/'schedule-mode.json',dict(mode='full-rate'));h.write(o/'feedback-mode.json',dict(mode='ack-then-hf'))
    h.write(o/'prepare.json',dict(stage='Map-4L',dataset='D07',arm='M',case='known-seed',roster_count=len(roster),dispositions=dict(why),sensor_CDR_exact=True,
        scan_frame='nominal_imu',one_time_reference_derived_prior=True,query_reference_trajectory_absent=True,map_observation_topic_in_bag=False,archived_map_pose_input=False,formal_accuracy=False,promotion=False))
def audit(o):
    live.audit(o);r=h.read(o/'G-report.json');r.update(stage='Map-4L-D07-M-live',one_time_reference_derived_prior=True,query_reference_trajectory_absent=True,formal_accuracy=False,promotion=False,shared_tape_sha256=sha(o/'shared-tape.json'))
    h.write(o/'G-report.json',r);assert r['map_factors']>0, 'No actual map factor: preserve result; mechanism not qualified'
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'prepare':prepare,'replay':live.replay,'audit':audit}[mode](*map(Path,a))
