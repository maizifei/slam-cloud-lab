"""Map-5-I: exact source reacquisition and real frozen Super-LIO mapping replay.
No reference, prior map, GNSS updates or HF in frontend. Capture sensor-only
read-only raw source, normalized IMU + original GNSS + LIO actual CDR, sampled
raw point times for later scan-end motion compensation and HF pairing.
"""
import collections,hashlib,json,math,os,signal,sqlite3,subprocess,sys,time
from decimal import Decimal
from pathlib import Path
import numpy as np,yaml
import rclpy
from rclpy.serialization import deserialize_message,serialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Imu,PointCloud2,NavSatFix
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg,CustomPoint
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt
sys.path.insert(0,str(U/'map5d'));import mag_inventory as inv
def jwrite(p,x):receipt.write(p,x)
def stamp(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def main(case,query,src,out):
    out.mkdir(parents=True,exist_ok=True);(out/'scans').mkdir(exist_ok=True)
    key='map5AG-MAG4D-'+case+'-native-qualified';lock=receipt.read(H/'INPUT_LOCK.json')[key]
    receipt.meta(lock);receipt.tree(lock,query)
    prior=receipt.read(query/'report.json');assert prior['stage']=='completed' and prior['sequence']==case
    a=prior['source'];ar=prior['bag_receipt'];assert a==ar['source']
    expected_headers=receipt.read(query/'sensor-header-roster.json');fixes=receipt.read(query/'gnss-rows.json')['/ublox_gps_node/fix']
    q=dict(stage='acquire',case=case,source=a,reference_read=False,prior_map_read=False,GNSS_fused=False,HF_started=False,promotion=False,formal_accuracy=False)
    jwrite(out/'report.json',q)
    src.parent.mkdir(parents=True,exist_ok=True,mode=0o700)
    cfg=src.parent/'rclone.conf';cfg.touch(mode=0o600);cfg.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
    def drive(args,timeout):
        p=subprocess.run(['rclone','--config',str(cfg),'--log-level','ERROR','--stats','0','--timeout','90s','--retries','1',*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
        assert p.returncode==0,'rclone failed'
        return p.stdout
    remote='gdrive:IROS26_Mag4D/'+a['path']
    try:
        m=inv.observed(json.loads(drive(['lsjson','--stat','--hash',remote],120)));assert (m['id'],m['size'],m['md5'],m['is_dir'])==(a['id'],a['bytes'],a['md5'],False)
        drive(['copyto',remote,str(src)],3600)
    finally:cfg.unlink(missing_ok=True)
    assert src.stat().st_size==a['bytes'] and receipt.sha(src)==ar['sha256'] and inv.digest(src,'md5')==a['md5']
    q['stage']='native_replay';q['source_verified']=True;jwrite(out/'report.json',q)
    cal=receipt.read(U/'map5ij'/'CALIBRATION.json');T=np.array(cal['T_imu_lidar']).reshape(4,4)
    # Prefer installed upstream Livox configuration (same pattern as historical MAG4D);
    # if absent use verified mapping-only frozen template, explicitly record fallback.
    from ament_index_python.packages import get_package_share_directory
    default=Path(get_package_share_directory('super_lio'))/'config/livox_360.yaml'
    base=default if default.is_file() else U/'map4s/mapping-frozen.yaml'
    p=yaml.safe_load(base.read_text());d=p['/**']['ros__parameters']
    d.update({'lio.ros.lidar_topic':'/mag4d/custom','lio.ros.imu_topic':'/livox/imu','lio.sensor.lidar_type':1,'lio.sensor.imu_type':0,
        'lio.extrinsic.lidar_imu':T[:3,3].tolist()+T[:3,:3].flatten(order='F').tolist(),'lio.map.save_map':False,'lio.relocation.update_map':False,
        'lio.relocation.init_pose':[0.]*6,'lio.output.robot':False,'lio.eva.timer':True})
    for key in ('map','dense','plan_env_world','plan_env_body','ml_map','planner'):d['lio.output.'+key]=False
    (out/'params.yaml').write_text(yaml.safe_dump(p));q.update(base_config=str(base),base_config_sha256=receipt.sha(base),params_sha256=receipt.sha(out/'params.yaml'),calibration=cal,pose_frame='imu_candidate',IMU_scale=9.80665)
    jwrite(out/'report.json',q)
    # Measurement tape, not ROS bag. Retain exact CDR and acquisition/callback clocks
    # independently; no source-clock fabrication for asynchronous LIO output.
    tape=sqlite3.connect(out/'measurements.sqlite3')
    tape.execute('CREATE TABLE measurements(id INTEGER PRIMARY KEY,topic TEXT,record_ns INTEGER,header_ns INTEGER,callback_mono_ns INTEGER,cdr BLOB)')
    count=collections.Counter();loc=[];scan_rows=[];last_record=None;base_record=None;started=None;skipped=0;clip=0;prev=None
    rclpy.init();node=rclpy.create_node('map5i_native_capture')
    def reliable(depth):return QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=depth,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    ip=node.create_publisher(Imu,'/livox/imu',reliable(500))
    lp=node.create_publisher(CustomMsg,'/mag4d/custom',reliable(20))
    def add(topic,record,h,raw):
        tape.execute('INSERT INTO measurements(topic,record_ns,header_ns,callback_mono_ns,cdr) VALUES(?,?,?,?,?)',(topic,record,h,time.monotonic_ns(),bytes(raw)))
    def cb(m):
        z=m.pose.pose;q0=z.orientation;v=z.position;n=stamp(m)
        loc.append((n,v.x,v.y,v.z,q0.x,q0.y,q0.z,q0.w,m.header.frame_id,m.child_frame_id))
        add('/lio/odom',last_record,n,serialize_message(m))
    sub=node.create_subscription(Odometry,'/lio/odom',cb,QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=500,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE))
    types={'/livox/imu':Imu,'/livox/lidar':PointCloud2,'/ublox_gps_node/fix':NavSatFix}
    dt=np.dtype({'names':['x','y','z','intensity','tag','line','timestamp'],'formats':['<f4']*4+['u1','u1','<f8'],'offsets':[0,4,8,12,16,17,18],'itemsize':26})
    # Required by the archived instrumented liblio.so. No binary or
    # algorithm changes; own dedicated trace directory for native frontend.
    trace=(out/'r2r2-trace').resolve();trace.mkdir()
    env=dict(os.environ,HF_E2CR2R2_TRACE_DIR=str(trace))
    q['runtime_trace_contract']=dict(variable='HF_E2CR2R2_TRACE_DIR',relative_directory='r2r2-trace',frozen_binary_unchanged=True);jwrite(out/'report.json',q)
    published={'/livox/imu':[],'/mag4d/custom':[]}
    with (out/'lio.log').open('w') as log:
        proc=subprocess.Popen(['ros2','run','super_lio','super_lio_node','--ros-args','--params-file',str((out/'params.yaml').resolve())],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            # DDS matched status can precede graph identity discovery. Require
            # a stable, isolated single RELIABLE reader for each input. Prefer
            # discovered super_lio name; UNKNOWN only allowed provisionally
            # after a full graph grace period. Real LIO output is mandatory.
            endpoints=[('/livox/imu',ip,500),('/mag4d/custom',lp,20)]
            deadline=time.monotonic()+35;stable_since=None;graph={};named=False
            while time.monotonic()<deadline:
                assert proc.poll() is None
                rclpy.spin_once(node,timeout_sec=.1)
                graph={}
                for topic,pub,depth in endpoints:
                    info=node.get_subscriptions_info_by_topic(topic)
                    graph[topic]=dict(published_reliability='RELIABLE',published_depth=depth,matched=pub.get_subscription_count(),subscribers=[dict(name=x.node_name,reliability=x.qos_profile.reliability.name,depth=x.qos_profile.depth) for x in info])
                ok=all(z['matched']==1 and len(z['subscribers'])==1 and z['subscribers'][0]['reliability']=='RELIABLE' and z['subscribers'][0]['name'] in ('super_lio','_NODE_NAME_UNKNOWN_') for z in graph.values())
                named=ok and all(z['subscribers'][0]['name']=='super_lio' for z in graph.values())
                stable_since=(stable_since or time.monotonic()) if ok else None
                if named and time.monotonic()-stable_since>=2:break
            stable=stable_since is not None and time.monotonic()-stable_since>=3 if not named else stable_since is not None and time.monotonic()-stable_since>=2
            graph_receipt=dict(endpoints=graph,named_super_lio=named,matched_single_reliable_stable=stable,isolated_ros_domain=os.environ.get('ROS_DOMAIN_ID'),identity_provisional=not named,requires_actual_lio_output=True)
            jwrite(out/'qos-association.json',graph_receipt);q['qos_matched']=graph_receipt;jwrite(out/'report.json',q)
            assert stable,graph_receipt
            print('RELIABLE input matched',json.dumps(graph_receipt),flush=True)
            with sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
                for topic,record,raw in db.execute("SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN ('/livox/lidar','/livox/imu','/ublox_gps_node/fix') ORDER BY m.timestamp,m.id"):
                    assert proc.poll() is None
                    record=int(record);assert prev is None or record>=prev;prev=record
                    if base_record is None:base_record=record;started=time.monotonic()
                    m=deserialize_message(raw,types[topic]);h=stamp(m);i=count[topic];count[topic]+=1
                    if topic in expected_headers:assert h==expected_headers[topic][i]
                    else:
                        f=fixes[i];assert int(f['header_ns'])==h and int(f['record_ns'])==record and f['raw_sha256']==hashlib.sha256(raw).hexdigest()
                    pub=None
                    if topic=='/livox/imu':
                        for k in 'xyz':setattr(m.linear_acceleration,k,float(getattr(m.linear_acceleration,k))*9.80665)
                        if m.linear_acceleration_covariance[0]>=0:m.linear_acceleration_covariance=[float(x)*9.80665**2 for x in m.linear_acceleration_covariance]
                        add(topic,record,h,serialize_message(m));pub=ip
                    elif topic=='/ublox_gps_node/fix':
                        add(topic,record,h,raw) # preserve GNSS but never publish to frontend
                    else:
                        assert m.point_step==26 and m.height==1 and not m.is_bigendian
                        v=np.frombuffer(m.data,dtype=dt,count=m.width)
                        times=v['timestamp'].astype(np.int64);lo,hi=int(times.min()),int(times.max())
                        assert abs(lo-h)<=2_000_000 and 90_000_000<=hi-lo<=110_000_000
                        if i%50==0:
                            xyz=np.column_stack([v[x] for x in 'xyz']);ok=np.isfinite(xyz).all(axis=1)
                            f=out/'scans'/(f'{i:05d}.npz');np.savez_compressed(f,xyz=xyz[ok],point_offset_ns=(times[ok]-h).astype(np.int32))
                            scan_rows.append(dict(source_index=i,header_ns=h,record_ns=record,scan_end_ns=hi,file=f.name,sha256=receipt.sha(f),raw_message_sha256=hashlib.sha256(raw).hexdigest(),points=int(ok.sum())))
                        if skipped==0:skipped=1;continue
                        v=v[np.argsort(v['timestamp'],kind='stable')];offset=v['timestamp'].astype(np.int64)-h
                        assert offset.min()>=-256 and offset.max()<110000000
                        clip+=int(np.count_nonzero((v['intensity']<0)|(v['intensity']>255)))
                        c=CustomMsg();c.header=m.header;c.timebase=h;c.point_num=len(v)
                        c.points=[CustomPoint(offset_time=int(max(0,o)),x=float(x['x']),y=float(x['y']),z=float(x['z']),reflectivity=int(np.clip(x['intensity'],0,255)),tag=int(x['tag']),line=int(x['line'])) for x,o in zip(v,offset)]
                        m=c;pub=lp
                    while time.monotonic()<started+(record-base_record)*1e-9:rclpy.spin_once(node,timeout_sec=.001)
                    last_record=record
                    if pub is not None:
                        pub.publish(m);published['/livox/imu' if pub is ip else '/mag4d/custom'].append(h);rclpy.spin_once(node,timeout_sec=0)
                    if topic=='/livox/lidar' and (count[topic] in (20,100,400) or count[topic]%1000==0):
                        tape.commit()
                        q.update(partial_source_counts=dict(count),partial_lio_count=len(loc),partial_sampled_scans=len(scan_rows),last_record_ns=record)
                        jwrite(out/'report.json',q)
                        print('native lidar',count[topic],'lio',len(loc),flush=True)
                        if count[topic]==400:
                            assert len(loc)>=10,'matched graph did not produce actual LIO during first 400 scans'
            deadline=time.monotonic()+8
            while time.monotonic()<deadline and proc.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
            assert proc.poll() is None
        finally:
            q.update(partial_source_counts=dict(count),partial_lio_count=len(loc),partial_sampled_scans=len(scan_rows),last_record_ns=last_record,frontend_returncode=proc.poll());jwrite(out/'report.json',q)
            tape.commit();tape.close()
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(15)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
            node.destroy_node();rclpy.shutdown()
    # Preserve exact publisher and instrumented receiver stamps for independent
    # delivery audit. Accept only explicit nanoseconds or sec/nanosec rows.
    def parse_line(s):
        f=s.strip().split()
        if len(f)==1:
            v=Decimal(f[0]);return int(v if abs(v)>Decimal('1e15') else v*Decimal(10**9))
        if len(f)==2 and all(x.isdecimal() for x in f):
            return int(f[0])*10**9+int(f[1])
        raise ValueError('unqualified receipt format')
    result={}
    for topic,key in [('/livox/imu','imu'),('/mag4d/custom','lidar')]:
        f=trace/('lio_'+key+'_received_ns.txt');p=trace/('published_'+key+'_ns.txt')
        p.write_text(''.join(str(n)+'\n' for n in published[topic]))
        assert f.is_file() and f.stat().st_size>0, f
        rows=f.read_text().splitlines()
        try:
            observed=[parse_line(x) for x in rows if x.strip()]
            want=published[topic];c0=collections.Counter(want);c1=collections.Counter(observed)
            result[key]=dict(published=len(want),observed=len(observed),missing=sum((c0-c1).values()),extra=sum((c1-c0).values()),ordered_exact=observed==want,parse_pass=True,sha256=receipt.sha(f))
        except (ValueError,ArithmeticError):
            result[key]=dict(published=len(published[topic]),observed_lines=len(rows),parse_pass=False,ordered_exact=False,sha256=receipt.sha(f))
    q['delivery_receipt']=result;jwrite(out/'delivery-receipt.json',result);jwrite(out/'report.json',q)
    expected=(len(expected_headers['/livox/lidar']),len(expected_headers['/livox/imu']),len(fixes))
    assert tuple(count[k] for k in ('/livox/lidar','/livox/imu','/ublox_gps_node/fix'))==expected
    assert len(scan_rows)==(expected[0]+49)//50 and len(loc)>=.95*expected[0]
    assert all(x['ordered_exact'] for x in result.values())
    t=np.array([r[0] for r in loc],np.int64);v=np.array([r[1:8] for r in loc]);assert np.isfinite(v).all() and (np.diff(t)>0).all() and np.max(abs(np.linalg.norm(v[:,3:],axis=1)-1))<.002
    with (out/'lio-ns.txt').open('w') as f:
        for r in loc:f.write(str(r[0])+' '+' '.join(format(x,'.17g') for x in r[1:8])+'\n')
    jwrite(out/'scan-roster.json',scan_rows);q.update(stage='completed',source_counts=dict(count),lio_count=len(t),lio_span_s=float((t[-1]-t[0])/1e9),max_lio_gap_s=float(np.max(np.diff(t))/1e9),lio_frames=sorted({(r[8],r[9]) for r in loc}),sampled_scans=len(scan_rows),skipped_first_scan=skipped,intensity_clipped=clip,
        lio_sha256=receipt.sha(out/'lio-ns.txt'),scan_roster_sha256=receipt.sha(out/'scan-roster.json'),measurement_cdr_tape_sha256=receipt.sha(out/'measurements.sqlite3'),full_raw_imu_normalized=True,raw_gnss_preserved=True,lio_stamp_semantics_to_audit=True,formal_accuracy=False,delivery_ordered_exact=all(x['ordered_exact'] for x in result.values()))
    q['native_lio_delivery_gate']=bool(q['delivery_ordered_exact'] and q['lio_span_s']>=.95*(expected_headers['/livox/lidar'][-1]-expected_headers['/livox/lidar'][0])/1e9 and q['max_lio_gap_s']<=1.0 and np.max(np.linalg.norm(np.diff(v[:,:3],axis=0),axis=1))<=2.0)
    jwrite(out/'report.json',q);print(json.dumps(q,allow_nan=False),flush=True);assert q['native_lio_delivery_gate']
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
