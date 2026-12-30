"""HF H-only D07 control. Uses normalized SI source packets and actual native
LIO callbacks. ROS delivery is reconstructed by source-clock dispatch watermark,
not elapsed wall time (native driver can run slower than source duration).
No GNSS, map, anchor, reference or double scaling.
"""
import collections,json,shutil,sqlite3,subprocess,sys
from pathlib import Path
import numpy as np,yaml
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4c'))
import hf_control as h
p=h.p;IMU,LIO=p.IMU,p.LIO
def prepare(archive,template,out):
    import rosbag2_py as rb
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    r=h.read(archive/'native-receipt.json');s=h.read(archive/'smoke.json');src=h.read(archive/'query-report.json')
    assert r['normalized_imu_SI'] and r['source_header_untouched'] and not any(r[k] for k in ('reference','map','gnss'))
    assert src['normalization']['imu_scale']==9.80665 and not src['reference_downloaded'] and not src['gnss_in_lio_view']
    assert h.read(archive/'view-after.json')['exact']
    # Archive contains only native consumer data, copied from the current run; previous
    # GNSS audit files are not downloaded into H.
    subprocess.run(['sha256sum','-c','H_INPUT_SHA256SUMS'],cwd=archive,check=True)
    h.receipt.tree(h.read(h.H/'ARTIFACT_LOCK.json')['map2-B1-H-evidence'],template)
    out.mkdir(parents=True,exist_ok=True);data=[];stamps=[];records=[];frames=collections.Counter();acc=[]
    with sqlite3.connect((archive/'normalized-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for i,(seq,t,b,frame,raw) in enumerate(db.execute('SELECT seq,stamp_ns,bag_ns,frame,data FROM packets ORDER BY seq'),1):
            assert seq==i;msg=deserialize_message(raw,Imu);assert p.epoch(raw)==t and msg.header.frame_id==frame
            assert not stamps or (t>stamps[-1] and b>=records[-1]);stamps.append(t);records.append(b);frames[frame]+=1
            ac=msg.linear_acceleration;g=msg.angular_velocity;v=np.array([ac.x,ac.y,ac.z,g.x,g.y,g.z]);assert np.isfinite(v).all();acc.append(float(np.linalg.norm(v[:3])))
            # Header frame rename only; no second g->SI and no axis rotation.
            msg.header.frame_id='imu';v2=serialize_message(msg);assert p.epoch(v2)==t and deserialize_message(v2,Imu)==msg
            data.append((IMU,b,v2))
    assert len(stamps)==r['imu_packets']==s['imu']==src['normalization']['counts']['/livox/imu']
    assert np.allclose(np.median(acc),src['raw_IMU_acc_norm']['median']*9.80665,rtol=1e-6)
    assert stamps[0]==src['source_time_audit']['/livox/imu']['first_ns'] and stamps[-1]==src['source_time_audit']['/livox/imu']['last_ns']
    qst=np.array([h.quantized(t) for t in stamps],dtype=np.int64);assert np.all(np.diff(qst)>0)
    low=[json.loads(line) for line in (archive/'lio-odom.jsonl').open()];assert len(low)==r['lio_outputs']==s['odom']
    counts=collections.Counter(z['stamp_ns'] for z in low);why=collections.Counter();selected=[];prev=-1;last_delivery=-1;epoch_errors=[];ages=[]
    for x in low:
        t=x['stamp_ns'];d=x['dispatch_bag_ns'];assert d is not None and x['frame']=='world' and x['child']==''
        v,e=h.normalized(x['pose']);idx=int(np.searchsorted(qst,t));delta=min(abs(int(qst[j])-t) for j in (idx-1,idx) if 0<=j<len(qst))
        why0='selected'
        if counts[t]!=1 or t<=prev:why0='ambiguous_or_nonmonotonic'
        elif delta>1000:why0='native_epoch_not_near_real_imu'
        elif d<t or d<last_delivery:why0='invalid_causal_dispatch'
        elif t+100_000_000>stamps[-1] or d>records[-1]:why0='terminal'
        elif d-t>400_000_000:why0='late_source_delivery'
        else:
            prev=t;last_delivery=d;epoch_errors.append(delta);ages.append(d-t)
            selected.append(dict(stamp_ns=t,delivery_bag_ns=d,raw_pose=x['pose'],normalized_pose=v.tolist(),norm_error=e,source_receive_mono_ns=x['recv_mono_ns'],near_native_IMU_epoch_error_ns=delta))
            m=Odometry();m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9;m.header.frame_id='lio_world';m.child_frame_id='imu'
            pos=m.pose.pose.position;ori=m.pose.pose.orientation;pos.x,pos.y,pos.z=map(float,v[:3]);ori.x,ori.y,ori.z,ori.w=map(float,v[3:])
            raw=serialize_message(m);assert p.epoch(raw)==t and deserialize_message(raw,Odometry)==m
            data.append((LIO,d,raw))
        why[why0]+=1
    z=dict(dataset='D07',query='circle_day_fwd_rev_02',source_native_artifact_exact=True,raw_imu_count=len(stamps),raw_imu_first_ns=stamps[0],raw_imu_last_ns=stamps[-1],
      raw_gap_max_ns=int(np.diff(stamps).max()),raw_gaps_over_100ms=int(np.sum(np.diff(stamps)>100_000_000)),native_pose_dispositions=dict(why),native_pose_count=len(low),
      selected_lio_count=len(selected),delivery_policy='actual native callback latest dispatched record epoch; no use of wall-time as source epoch; no restamp; no synthetic tail',
      nearest_quantized_IMU_epoch_error_max_ns=max(epoch_errors,default=None),source_delivery_age_ms_p95=float(np.percentile(ages,95)/1e6) if ages else None,
      raw_imu_units_hypothesis='MAG4D normalization 9.80665 g-to-SI; no second scale; not calibrated',normalized_acc_norm_median=float(np.median(acc)),
      source_IMU_frames=dict(frames),imu_axes_hypothesis='nominal IMU axes; frame rename only',raw_pose_normalization_bound=.002,gnss=False,map=False,seed=False,reference=False,promotion=False)
    h.write(out/'source-plan.json',z);h.write(out/'lio-roster.json',selected);print(json.dumps(z,indent=2),flush=True)
    assert len(selected)>=.95*len(low),why
    cfg=yaml.safe_load((template/'arm/adapter.yaml').read_text());core=yaml.safe_load((template/'arm/core.yaml').read_text())
    prm=core['/rtk_hf_estimator']['ros__parameters'];assert prm['sensor_params']['isImuAccInG'] is False
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];assert a['enable_gnss'] is False and a['enable_map'] is False and a['joint_map_enu_mode']=='off'
    a.update(base=[0.,0.,0.],antenna=[0.,0.,0.],output_dir='REPLAY_OUTPUT_DIR')
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(template/'arm/core.yaml',out/'core.yaml')
    (out/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in (IMU,LIO)}))
    data.sort(key=lambda x:(x[1],0 if x[0]==IMU else 1));w=rb.SequentialWriter()
    w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for k,typ in [(IMU,'sensor_msgs/msg/Imu'),(LIO,'nav_msgs/msg/Odometry')]:w.create_topic(rb.TopicMetadata(id=0,name=k,type=typ,serialization_format='cdr'))
    for k,t,raw in data:w.write(k,raw,t)
    del w
    assert list(p.rows(out/'bag'))==data
    q=p.fingerprint(data);assert q[IMU]['header_ns']==stamps and q[LIO]['header_ns']==[x['stamp_ns'] for x in selected]
    h.write(out/'input.json',q);h.write(out/'source.json',dict(arm='H',map_rows=[],source_bootstrap=None))
def audit(out):
    h.audit(out);r=h.read(out/'H0-report.json');r.update(stage='Map-4J-D07-H',full_span_expected_s=(r['source_plan']['raw_imu_last_ns']-r['source_plan']['raw_imu_first_ns'])/1e9,normalized_once=True)
    h.write(out/'H0-report.json',r);print(json.dumps(r,indent=2))
    assert r['hf_span_s']>=r['full_span_expected_s']-5 and r['hf_max_output_gap_s']<=.2
def replay(out):
    # Identical frozen replay implementation; only extend host watchdog for 822 s input.
    import inspect
    full=h.native();src=inspect.getsource(full.replay);assert src.count('time.monotonic()-start<740')==1
    src=src.replace('time.monotonic()-start<740','time.monotonic()-start<1100')
    # Keep existing endpoint, QoS, callback and bag integrity gates.
    namespace=dict(vars(full));exec(compile(src,'Map4J-long-watchdog','exec'),namespace);namespace['replay'](out)
if __name__=='__main__':
    mode,*args=sys.argv[1:];{'prepare':prepare,'replay':replay,'audit':audit}[mode](*map(Path,args))
