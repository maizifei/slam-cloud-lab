"""Actual MOLA bridge D04 1x, explicit point-to-point configuration; direct map->LiDAR TF only."""
import csv,json,os,sqlite3,subprocess,sys,threading,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from e06_b2e4b2r1_probe import sha,read,write,snapshot,graph,run,stop,launch_args,LOCK_SHA,MOLA_CLI
CLIP='b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'
LAUNCH='056a2c84ece6f4384e824a12f9ef56627f3117ab15ea94a11964f85d9b31a2ae'
PIPE='346ab6f6b5c41c52d932ead79de8e36d9c7f310730cc4957b24f09c693b9a69d'
ENV='eee7981049b8d7b30099dbf37d4351801acfac7d4f90190095f5be8776f579f9'
def ns(t):return t.sec*10**9+t.nanosec
def main(rt,mapdir,old,out,work):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu,PointCloud2
    from rosgraph_msgs.msg import Clock
    from tf2_msgs.msg import TFMessage
    out.mkdir(parents=True,exist_ok=True);work.mkdir(parents=True,exist_ok=True)
    full=os.environ.get('E06_LONG_PROFILE')=='FULL_CATALOG'
    if full:
        from e06_b2e5b_runtime import verify_runtime
        verify_runtime('D04',rt)
    else:assert sha(rt/'manifest.json')==CLIP
    assert sha(old)==ENV
    m=read(rt/'manifest.json');s=read(rt/'seed.json')
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(rt/f)==m[k]
    lp=Path(__file__).parent/'evidence/e06/B2-E3-B2/native-maps-lock.json';assert sha(lp)==LOCK_SHA
    lock=read(lp)['maps']['S4']['FULL'];assert lock['geometry_pass'] and snapshot(mapdir)==lock['native_files'] and m['map_sha256']==lock['map_variant']['source_map_sha256']
    exe=Path('/opt/ros/jazzy/bin/mola-lidar-odometry-cli');assert sha(exe)==MOLA_CLI
    share=Path('/opt/ros/jazzy/share/mola_lidar_odometry');lf=share/'ros2-launchs/ros2-lidar-odometry.launch.py';pipe=share/'pipelines/lidar3d-icp.yaml'
    assert sha(lf)==LAUNCH and sha(pipe)==PIPE
    cfg=read(old);assert cfg['MOLA_MAPPING_ENABLED']=='false' and cfg['MOLA_SCAN_POINT_STAMPS_ADJUST_METHOD']=='TimestampAdjustMethod::None'
    pose=[float(cfg['MOLA_INITIAL_'+x]) for x in ('X','Y','Z','YAW','PITCH','ROLL')]
    assert np.allclose(pose[:3],s['pose_xyzw'][:3],atol=1e-10) and (Rotation.from_euler('ZYX',pose[3:],degrees=True).inv()*Rotation.from_quat(s['pose_xyzw'][3:])).magnitude()<1e-7
    env=dict(os.environ);env.update(cfg);env['MOLA_LOAD_MM']=str((mapdir/'map.mm').resolve());(mapdir/'map.mm').chmod(0o444)
    opts={'lidar_topic_name':'/benchmark/points','imu_topic_name':'/benchmark/imu','lidar_topic_type':'PointCloud2',
          'mola_initial_map_mm_file':env['MOLA_LOAD_MM'],'mola_lo_pipeline':str(pipe),'start_mapping_enabled':'False',
          'initial_localization_method':'InitLocalization::FixedPose','initial_pose':json.dumps(pose),'start_active':'True',
          'mola_tf_base_link':'livox_frame','mola_lo_reference_frame':'map','publish_localization_following_rep105':'False',
          'localization_publish_tf_source':'lidar_odometry','use_state_estimator':'False','use_imu_for_lio':'False','mola_deskew_method':'MotionCompensationMethod::Linear',
          'ignore_lidar_pose_from_tf':'True','ignore_imu_pose_from_tf':'True','gnss_mode':'none','gnss_topic_name':'/not_present','gpsfix_topic_name':'/not_present_gpsfix',
          'generate_simplemap':'False','publish_local_map':'False','forward_ros_tf_odom_to_mola':'False','use_sim_time':'True','use_mola_gui':'False','use_rviz':'False',
          'adaptive_decimation':'False','lidar_qos_reliability':'reliable','imu_qos_reliability':'reliable','lidar_qos_depth':'10','imu_qos_depth':'1000'}
    rc,txt=run(['ros2','launch','mola_lidar_odometry',lf.name,'--show-args'],out,'launch-args.txt',35)
    assert rc==0 and set(opts)<=launch_args(txt)
    cmd=['ros2','launch','mola_lidar_odometry',lf.name]+[f'{k}:={v}' for k,v in opts.items()]
    write(out/'command.json',cmd);write(out/'environment.json',dict(cfg,MOLA_LOAD_MM=env['MOLA_LOAD_MM']));write(out/'launch-overrides.json',opts)
    profile=os.environ.get('E06_MOLA_PACING_PROFILE','')
    num,den={'HALF':(1,2),'ONE':(1,1),'DOUBLE':(2,1)}[profile] if profile else (1,1)
    stage='E06-B2-E5-E3' if full else ('E06-B2-E4-B4-B' if profile else 'E06-B2-E4-B2-R2')
    result=dict(stage=stage,method='S4',dataset='D04',input_interface_ready=False,online_interface_ready=False,map_unchanged=False,launch_sha256=LAUNCH,pipeline_sha256=PIPE,map_before=lock['native_files'],reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False)
    r=dict(stage=stage,method='S4',dataset='D04',source_manifest_sha256=sha(rt/'manifest.json'),seed_sha256=m['seed_sha256'],source_map_sha256=m['map_sha256'],seed_stamp_ns=s['stamp_ns'],seed_calls=0,constructor_seed_count=1,seed_pose_xyzw=s['pose_xyzw'],rate=num/den,pacing_profile=profile or 'ONE',complete=False,reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False,qualification='single fixed constructor seed; no pre-seed scans or IMUs, same offline input interval; only direct T_map_livox_frame native TF accepted')
    if full:
        assert not profile and m['s1_cloud_topic']=='/livox/points'
        r['catalog_sha256']=m['catalog_sha256']
    def native_resources(pid):
        todo=[pid];found=[]
        while todo:
            q=todo.pop()
            try:
                base=Path('/proc')/str(q)
                todo.extend(map(int,(base/'task'/str(q)/'children').read_text().split()))
                exe=Path(os.readlink(base/'exe')).name
                if exe in ('mola-cli','mola-lidar-odometry-cli'):
                    stat=(base/'stat').read_text().rsplit(')',1)[1].split()
                    hwm=next(int(x.split()[1]) for x in (base/'status').read_text().splitlines() if x.startswith('VmHWM:'))
                    found.append(dict(pid=q,exe=exe,native_cpu_ticks=int(stat[11])+int(stat[12]),clock_ticks_per_sec=os.sysconf('SC_CLK_TCK'),native_rss_hwm_kib=hwm))
            except (OSError,ValueError,StopIteration):pass
        return dict(**found[0],scope='single observed native MOLA descendant; excludes launcher and driver') if len(found)==1 else None
    p=None;log=None;node=None;ex=None;thread=None;poses=[];alltf=[];sends=[];counts={'/livox/imu':0,'/livox/points':0}
    try:
        log=(out/'native.log').open('w');p=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=env,cwd=work)
        for _ in range(15):
            g=graph(out,p);result['graph']=g
            if g['points_subscriber'] and g['imu_subscriber'] and g['process_alive']:break
            time.sleep(1)
        assert g['points_subscriber'] and g['imu_subscriber'] and p.poll() is None
        result['input_interface_ready']=True
        native_log=(out/'native.log').read_text()
        assert 'Map loaded successfully' in native_log and 'point-to-point 3D ICP with voxelized maps' in native_log and 'GICP (Generalized ICP)' not in native_log, 'wrong native pipeline or map not loaded'
        rclpy.init();node=Node('e06_mola_paced_driver')
        reli=lambda d:QoSProfile(depth=d,reliability=ReliabilityPolicy.RELIABLE)
        best=lambda d:QoSProfile(depth=d,reliability=ReliabilityPolicy.BEST_EFFORT)
        pp=node.create_publisher(PointCloud2,'/benchmark/points',reli(10));pi=node.create_publisher(Imu,'/benchmark/imu',reli(1000));clk=node.create_publisher(Clock,'/clock',best(10))
        def tf(msg):
            seen=time.monotonic_ns()
            for x in msg.transforms:
                a=x.transform.translation;b=x.transform.rotation;t=ns(x.header.stamp);v=[a.x,a.y,a.z,b.x,b.y,b.z,b.w]
                alltf.append([t,seen,x.header.frame_id,x.child_frame_id,*v])
                if x.header.frame_id=='map' and x.child_frame_id=='livox_frame':poses.append([t,seen,'map',*v])
        node.create_subscription(TFMessage,'/tf',tf,best(1000));ex=SingleThreadedExecutor();ex.add_node(node);thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
        end=time.monotonic()+30
        while pp.get_subscription_count()==0 or pi.get_subscription_count()==0:
            assert p.poll() is None and time.monotonic()<end;time.sleep(.05)
        first=last=None
        with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            for topic,stamp,arrival,data in db.execute("SELECT topic,stamp_ns,bag_ns,data FROM packets WHERE topic IN ('/livox/points','/livox/imu') AND stamp_ns>=? AND bag_ns>=? ORDER BY seq",(s['stamp_ns'],s['bag_ns'])):
                if first is None:first=arrival;t0=time.monotonic_ns()+200_000_000
                assert p.poll() is None and (last is None or arrival>=last);last=arrival;target=t0+(arrival-first)*den//num
                msg=deserialize_message(data,Imu if topic=='/livox/imu' else PointCloud2);assert ns(msg.header.stamp)==stamp
                if topic=='/livox/imu':
                    for a in ('x','y','z'):setattr(msg.linear_acceleration,a,getattr(msg.linear_acceleration,a)*9.80665)
                    if msg.linear_acceleration_covariance[0]>=0:msg.linear_acceleration_covariance=[x*9.80665**2 for x in msg.linear_acceleration_covariance]
                while time.monotonic_ns()<target:time.sleep(max(0,min(.002,(target-time.monotonic_ns())/1e9)))
                c=Clock();c.clock.sec=arrival//10**9;c.clock.nanosec=arrival%10**9;clk.publish(c);sent=time.monotonic_ns()
                if topic=='/livox/imu':pi.publish(msg)
                else:assert msg.header.frame_id=='livox_frame';pp.publish(msg);sends.append([stamp,arrival,target,sent])
                counts[topic]+=1
        assert sends and sends[0][0]==s['stamp_ns']
        time.sleep(3);r['complete']=p.poll() is None
        result['online_interface_ready']=r['complete'] and len(poses)>1
        r['resources']=native_resources(p.pid)
        result['post_replay_graph']=graph(out,p)
    finally:
        if ex:ex.shutdown(timeout_sec=3)
        if thread:thread.join(timeout=3)
        if node:node.destroy_node();rclpy.shutdown()
        stop(p)
        if log:log.close()
        result['map_after']=snapshot(mapdir);result['map_unchanged']=result['map_after']==lock['native_files']
        for fn,header,rr in [('cloud-sends.csv',['stamp_ns','bag_ns','release_ns','send_ns'],sends),('poses.csv',['stamp_ns','receive_ns','frame_id','x','y','z','qx','qy','qz','qw'],poses),
           ('tf-all.csv',['stamp_ns','receive_ns','frame_id','child_frame_id','x','y','z','qx','qy','qz','qw'],alltf)]:
            with (out/fn).open('w') as f:c=csv.writer(f);c.writerow(header);c.writerows(rr)
            r[fn+'_sha256']=sha(out/fn)
        r.update(published_counts=counts,pose_rows=len(poses),tf_rows=len(alltf),native_status_available=False)
        write(out/'replay-receipt.json',r);write(out/'result.json',result)
    assert result['map_unchanged'] and result['online_interface_ready'],'native direct TF not qualified; retain actual data'
if __name__=='__main__':main(*map(Path,sys.argv[1:]))

