"""Native HF H-only diagnostic control on recovered real sensor archive.
No map, GNSS, reference, seed or synthetic IMU. Raw g->SI is explicit
provisional hypothesis (not a dataset calibration). Frozen core/binary.
"""
import collections,csv,json,math,shutil,sqlite3,sys
from pathlib import Path
import numpy as np,yaml
from recover import native_inputs,verify_imu,normalized,quantized,H,U,read,write,lines,sha,receipt
sys.path.insert(0,str(U/'map1c3b2'))
import plan as p
IMU,LIO=p.IMU,p.LIO
def plan(ds,archive):
    r,m=native_inputs(ds,archive);imu,ts=verify_imu(archive)
    low=lines(archive/'lio-odom.jsonl');assert len(low)==r['lio_outputs']
    counts=collections.Counter(x['stamp_ns'] for x in low)
    states=set(quantized(t) for t in ts);selected=[];reasons=collections.Counter();prev=-1
    for x in low:
        t=x['stamp_ns'];d=r['first_bag_ns']+x['recv_mono_ns']-r['schedule_mono_ns'];v,e=normalized(x['pose'])
        assert x['frame']=='world' and x['child']=='' and t in states and d>=t
        reason='selected'
        if counts[t]!=1:reason='ambiguous_native_stamp'
        elif t<=prev:reason='nonmonotonic_native_stamp'
        elif t+100_000_000>ts[-1] or d>int(imu[-1]['bag_ns']):reason='insufficient_real_terminal_IMU'
        else:
            prev=t;selected.append(dict(stamp_ns=t,delivery_bag_ns=d,raw_pose=x['pose'],normalized_pose=v.tolist(),norm_error=e,
                source_receive_mono_ns=x['recv_mono_ns']))
        reasons[reason]+=1
    assert len(selected)>=3 and len(selected)+sum(v for k,v in reasons.items() if k!='selected')==len(low)
    return imu,selected,dict(dataset=ds,source_native_artifact_exact=True,raw_imu_count=len(imu),raw_imu_first_ns=int(ts[0]),raw_imu_last_ns=int(ts[-1]),
        raw_gap_max_ns=int(np.diff(ts).max()),raw_gaps_over_100ms=read(archive/'raw-source.json')['imu_gaps_over_100ms'],
        native_pose_dispositions=dict(reasons),native_pose_count=len(low),selected_lio_count=len(selected),delivery_policy='native recorded receive mapped to original bag schedule; original state epoch unchanged; no synthetic tail',
        raw_imu_units_hypothesis='acceleration g, exact constant 9.806 from frozen HF gravityMagnitude; not calibrated',
        imu_axes_hypothesis='native S3 uses raw IMU vector without rotation; rename only to imu; nominal physical frame not certified',
        raw_pose_normalization_bound=.002,gnss=False,map=False,seed=False,reference=False,promotion=False)
def prepare(ds,archive,template,out):
    import rosbag2_py as rb
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    receipt.tree(read(H/'ARTIFACT_LOCK.json')['map2-B1-H-evidence'],template)
    imu,selected,z=plan(ds,archive);out.mkdir(parents=True,exist_ok=True)
    write(out/'source-plan.json',z);write(out/'lio-roster.json',selected)
    cfg=yaml.safe_load((template/'arm/adapter.yaml').read_text());core=yaml.safe_load((template/'arm/core.yaml').read_text())
    prm=core['/rtk_hf_estimator']['ros__parameters'];scale=float(prm['initialization_params']['gravityMagnitude'])
    assert scale==9.806 and prm['sensor_params']['isImuAccInG'] is False
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];assert a['enable_gnss'] is False and a['enable_map'] is False and a['joint_map_enu_mode']=='off'
    # Body origin for this experiment is IMU, not Construction base/antenna.
    a.update(base=[0.,0.,0.],antenna=[0.,0.,0.],output_dir='REPLAY_OUTPUT_DIR')
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(template/'arm/core.yaml',out/'core.yaml')
    (out/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in (IMU,LIO)}))
    data=[]
    with sqlite3.connect((archive/'raw-imu.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for i,(_,topic,t,b,raw) in enumerate(db.execute('SELECT seq,topic,stamp_ns,bag_ns,data FROM packets ORDER BY seq')):
            msg=deserialize_message(raw,Imu);x=imu[i];assert topic==IMU and (t,b)==(int(x['stamp_ns']),int(x['bag_ns'])) and msg.header.frame_id==x['frame']=='livox_frame'
            ac=msg.linear_acceleration;g=msg.angular_velocity
            assert [ac.x,ac.y,ac.z,g.x,g.y,g.z]==[float(x[k]) for k in ('ax_raw','ay_raw','az_raw','gx_raw','gy_raw','gz_raw')]
            msg.header.frame_id='imu';ac.x*=scale;ac.y*=scale;ac.z*=scale
            if msg.linear_acceleration_covariance[0]!=-1:
                msg.linear_acceleration_covariance=[float(c)*scale*scale for c in msg.linear_acceleration_covariance]
            serial=serialize_message(msg);assert p.epoch(serial)==t and deserialize_message(serial,Imu)==msg
            data.append((IMU,b,serial))
    for x in selected:
        v=x['normalized_pose'];t=x['stamp_ns'];m=Odometry();m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9
        m.header.frame_id='lio_world';m.child_frame_id='imu';pos=m.pose.pose.position;ori=m.pose.pose.orientation
        pos.x,pos.y,pos.z=v[:3];ori.x,ori.y,ori.z,ori.w=v[3:]
        b=serialize_message(m);assert p.epoch(b)==t and deserialize_message(b,Odometry)==m
        data.append((LIO,x['delivery_bag_ns'],b))
    data.sort(key=lambda x:(x[1],0 if x[0]==IMU else 1));w=rb.SequentialWriter()
    w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for k,typ in [(IMU,'sensor_msgs/msg/Imu'),(LIO,'nav_msgs/msg/Odometry')]:
        w.create_topic(rb.TopicMetadata(id=0,name=k,type=typ,serialization_format='cdr'))
    for n,t,b in data:w.write(n,b,t)
    del w
    assert list(p.rows(out/'bag'))==data
    q=p.fingerprint(data);assert set(q)=={IMU,LIO} and q[IMU]['count']==len(imu) and q[LIO]['count']==len(selected)
    assert q[IMU]['header_ns']==[int(x['stamp_ns']) for x in imu] and q[LIO]['header_ns']==[x['stamp_ns'] for x in selected]
    write(out/'input.json',q);write(out/'source.json',dict(arm='H',map_rows=[],source_bootstrap=None))
def native():
    sys.path.insert(0,str(U/'map1c3b3'));import full
    return full
def replay(out):native().replay(out)
def audit(out):
    f=native();d=out/'run';q=p.read(out/'input.json');planr=read(out/'source-plan.json');s=read(d/'adapter_summary.json')
    input_exact=p.fingerprint(p.rows(out/'bag'))==q
    im=f.s.nsrows(d/'imu_received_ns.txt');lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum')
    imu_exact=im==q[IMU]['header_ns'];lio_exact=len(lio)==q[LIO]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    zero=all(s.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown','map_seen','map_submitted','map_pending')) and not s['heading_locked']
    assert not (d/'gnss_received_ns.txt').exists() and not (d/'map_prior_received_ns.txt').exists()
    buf,mx=f.factor_audit(d,s);assert len(buf['MapAbsolute'])==len(buf['GNSS_fixed'])==0
    rep=dict(stage='Map-4-H0',dataset=planr['dataset'],raw_imu_callback_exact=imu_exact,lio_pose_callback_exact=bool(lio_exact),
      bag_CDR_exact=bool(input_exact),actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','GNSS_fixed','MapAbsolute')},
      graph_association_max_s=mx,lio_pending=s['lio_pending_at_shutdown'],all_absolute_sources_off=bool(zero),hf_samples=len(tr),
      hf_span_s=float(tr[-1,0]-tr[0,0]),hf_max_output_gap_s=float(np.max(np.diff(tr[:,0]))),
      hf_max_position_step_m=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1))),
      original_imu_gap_max_s=planr['raw_gap_max_ns']/1e9,core_sha256=sha(out/'core.yaml'),source_plan=planr,
      no_reference_or_map_used=True,imu_scale_and_startup_not_certified=True,physical_frame_not_certified=True,formal_accuracy=False,promotion=False)
    write(out/'H0-report.json',rep);print(rep,flush=True)
    assert input_exact and imu_exact and lio_exact and zero and len(buf['LioAbsolute'])>0 and s['lio_pending_at_shutdown']==0
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='plan':
        _,_,z=plan(a[0],Path(a[1]));print(json.dumps(z,indent=2))
    elif mode=='prepare':prepare(a[0],*map(Path,a[1:]))
    elif mode=='replay':replay(Path(a[0]))
    elif mode=='audit':audit(Path(a[0]))
