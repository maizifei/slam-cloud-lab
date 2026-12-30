"""Map-4G: serialize common IMU/LIO exactly once, fork bytes to all arms.
Archive full bag bytes and immutable receipts. Diagnostic map-only mode; no GNSS.
"""
import collections,csv,json,shutil,subprocess,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4f'))
from hf_native import h
import hf_map as old
p=h.p
IMU,LIO,MAP,ANCHOR,GNSS=p.IMU,p.LIO,p.MAP,p.ANCHOR,p.GNSS
def cases(ds):
    return {'D03':{'M26':'normal-priority-26'},'D04':{'M52':'normal-priority-52','Mfull':'full'}}[ds]
def select(ds,case,native,b2,catalog,source=None):
    rep=h.read(b2/'report.json');a=h.read(b2/'fixed-binding.json');seed=h.read(catalog/'seed.json')
    assert rep['stage']=='Map-4-B2' and rep['dataset']==ds and rep['map_case']==case and rep['no_reference_trajectory_access'] and not rep['hf_factor_admission']
    assert rep['source_roster_sha256']==h.sha(native/'native-body-roster.json') and seed['stamp_ns']==a['seed_ns']
    cat=h.read(catalog/'manifest.json');assert cat['dataset']==ds and h.sha(catalog/'seed.json')==cat['seed_sha256']
    imu,lio,z=h.plan(ds,native) if source is None else source
    valid={x['stamp_ns'] for x in lio}
    boot=int(seed['stamp_ns'])
    approvers=[x for x in imu if int(x['stamp_ns'])>=boot+300_000_000 and int(x['bag_ns'])>=int(seed['bag_ns'])+200_000_000]
    assert approvers;ap=int(approvers[0]['stamp_ns']);delivery=int(approvers[0]['bag_ns'])
    assert 100_000_000<=ap-boot<=2_000_000_000
    T=np.eye(4);T[:3,3]=seed['pose_xyzw'][:3];T[:3,:3]=Rotation.from_quat(seed['pose_xyzw'][3:]).as_matrix()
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
            T=np.array(x['causal']['T_map_imu']);assert T.shape==(4,4) and np.isfinite(T).all() and abs(np.linalg.det(T[:3,:3])-1)<1e-7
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
def file_manifest(root):
    return {f.relative_to(root).as_posix():h.sha(f) for f in sorted(root.rglob('*')) if f.is_file() and f.name!='shared-manifest.json'}
def verify(root):
    z=h.read(root/'shared-manifest.json');assert z['stage']=='Map-4G-shared' and z['files']==file_manifest(root)
    source=p.fingerprint(p.rows(root/'H'/'bag'));assert source==h.read(root/'H'/'input.json') and p.compact(source)==z['common']
    return z
def fork(base,odir,z):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    shutil.copytree(base,odir,ignore=shutil.ignore_patterns('bag'))
    h.write(odir/'map-plan.json',z)
    cfg=yaml.safe_load((odir/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    a.update(enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,map_anchor_mode='dataset_diagnostic',
        map_b1_report_sha256=z['source_bootstrap']['anchor_b1_report_sha256'],map_anchor_asset_sha256=z['map_sha256'],
        map_anchor_boot_ns=z['bootstrap_ns'],map_anchor_approval_ns=z['approval_ns'],
        map_anchor_seed_id=z['seed_id'],map_anchor_validation_ids=z['validation_ids'])
    assert a['enable_gnss'] is False and a['joint_map_enu_mode']=='off'
    (odir/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    def odom(t,T,cov):
        m=Odometry();m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9;m.header.frame_id='prior_map';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
        m.pose.covariance=cov;v=serialize_message(m);assert deserialize_message(v,Odometry)==m and p.epoch(v)==t;return v
    cov=[0.]*36
    for i in range(6):cov[7*i]=.25 if i<3 else .04
    common=list(p.rows(base/'bag'));data=common.copy()
    data.append((ANCHOR,z['approval_delivery_ns'],odom(z['bootstrap_ns'],np.array(z['source_bootstrap']['T_map_imu_at_bootstrap']),[0.]*36)))
    for x in z['map_rows']:data.append((MAP,x['delivery_ns'],odom(x['source_ns'],np.array(x['T_map_imu']),cov)))
    data.sort(key=lambda x:(x[1],(IMU,LIO,ANCHOR,MAP).index(x[0])))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(odir/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n in (IMU,LIO,ANCHOR,MAP):w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==IMU else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for n,t,v in data:w.write(n,v,t)
    del w
    actual=list(p.rows(odir/'bag'));assert actual==data
    assert [x for x in actual if x[0] in (IMU,LIO)]==common
    Q=p.fingerprint(actual);q=h.read(base/'input.json');assert all(Q[k]==q[k] for k in q)
    h.write(odir/'input.json',Q);h.write(odir/'source.json',dict(arm='M050',source_bootstrap=z['source_bootstrap'],map_rows=z['map_rows']))
    (odir/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in Q}))
def child(bag):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    out=[]
    for n,t,b in p.rows(bag):
        if n!=LIO:continue
        d=deserialize_message(b,Odometry);v=serialize_message(d);assert deserialize_message(v,Odometry)==d
        out.append(v.hex())
        if len(out)==64:break
    print(json.dumps(out))
def probe(bag):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    original=[b for n,t,b in p.rows(bag) if n==LIO][:64]
    def serial():
        return [bytes.fromhex(x) for x in json.loads(subprocess.check_output([sys.executable,__file__,'probe-child',str(bag)],text=True))]
    a,b=serial(),serial();assert len(a)==len(b)==len(original)==64
    offsets=collections.Counter();different=0;original_diffs=0
    for o,x,y in zip(original,a,b):
        assert len(o)==len(x)==len(y)
        assert deserialize_message(o,Odometry)==deserialize_message(x,Odometry)==deserialize_message(y,Odometry)
        d=[i for i,(u,v) in enumerate(zip(x,y)) if u!=v]
        if d:different+=1;offsets.update(d)
        original_diffs+=int(o!=x or o!=y)
    return dict(samples=64,independent_process_serialization_semantic_exact=True,interprocess_bytes_differ_count=different,
        original_vs_reserialized_bytes_differ_count=original_diffs,differing_byte_offsets=dict(sorted(offsets.items())),
        original_M0_missing_bag_bytes_cannot_attribute_exact_offsets=True,bytes_not_rewritten_or_canonicalized=True)
def prepare(ds,native,catalog,template,root,b2paths):
    root.mkdir(parents=True,exist_ok=True);assert not (root/'H').exists()
    h.prepare(ds,native,template,root/'H');q=h.read(root/'H'/'input.json')
    h.write(root/'H'/'common-input.json',p.compact(q));source=h.plan(ds,native)
    arms={};bundles=cases(ds);assert set(b2paths)==set(bundles)
    for arm,case in bundles.items():
        z=select(ds,case,native,b2paths[arm],catalog,source);fork(root/'H',root/arm,z)
        arms[arm]=dict(case=case,selected=z['clean_map_count'],plan_sha256=h.sha(root/arm/'map-plan.json'),dispositions=z['dispositions'],
            input=p.compact(h.read(root/arm/'input.json')))
    P=probe(root/'H'/'bag');h.write(root/'cdr-probe.json',P);print(P,flush=True)
    z=dict(stage='Map-4G-shared',dataset=ds,source_roster_sha256=h.sha(native/'native-body-roster.json'),common=p.compact(q),
        arms=arms,raw_imu_lio_forked_without_reserialization=True,no_reference_trajectory=True,GNSS=False,formal_accuracy=False,
        files=file_manifest(root))
    h.write(root/'shared-manifest.json',z);verify(root);print('shared tape',ds,p.compact(q),{k:v['selected'] for k,v in arms.items()},flush=True)
def checkout(root,arm,out):
    z=verify(root);assert arm=='H' or arm in z['arms']
    shutil.copytree(root/arm,out);h.write(out/'shared-manifest.json',z)
    assert p.fingerprint(p.rows(out/'bag'))==h.read(out/'input.json')
def audit(ds,arm,out):
    z=h.read(out/'shared-manifest.json');assert z['dataset']==ds
    q=h.read(out/'input.json');assert p.compact({k:q[k] for k in (IMU,LIO)})==z['common']
    assert p.fingerprint(p.rows(out/'bag'))==q
    old.audit('H' if arm=='H' else 'M',out)
    r=h.read(out/'M0-report.json');r.update(stage='Map-4G-graph-'+arm,dataset=ds,arm=arm,shared_manifest_sha256=h.sha(out/'shared-manifest.json'),common_input=z['common'])
    h.write(out/'G-report.json',r);print(r,flush=True)
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='plan':
        print(json.dumps(select(a[0],a[1],*map(Path,a[2:])),indent=2))
    elif mode=='prepare':
        ds,n,c,t,o,*rest=a;prepare(ds,*map(Path,(n,c,t,o)),{x.split('=',1)[0]:Path(x.split('=',1)[1]) for x in rest})
    elif mode=='checkout':checkout(Path(a[0]),a[1],Path(a[2]))
    elif mode=='replay':h.replay(Path(a[0]))
    elif mode=='audit':audit(a[0],a[1],Path(a[2]))
    elif mode=='probe-child':child(Path(a[0]))
