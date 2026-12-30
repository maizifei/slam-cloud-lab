"""Matched native Super-LIO LIO-only and immutable map relocation diagnostic.
Identical fixed post-seed CustomMsg+IMU subset, no reference timeline at runtime.
"""
import csv,json,math,os,signal,sqlite3,subprocess,sys,time,hashlib,struct,re
import numpy as np
from scipy.spatial.transform import Rotation
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from livox_ros_driver2.msg import CustomMsg
from prepare import read
from e06_tape import sha
from controlled import head

def ns(s):return int(s.sec)*1_000_000_000+int(s.nanosec)

def main(ds,mode,runtime,install,out):
    out.mkdir(parents=True,exist_ok=True)
    # New profiles explicitly request only the native memory-map update flag.
    requested_profile=mode
    assert mode in ('LIO','MAP','MAP_OFF','MAP_ON')
    map_update=mode=='MAP_ON'
    if mode in ('MAP_OFF','MAP_ON'):mode='MAP'
    expected_files={'tape.sqlite','manifest.json'}|({'map.pcd','seed.json'} if mode=='MAP' else set())
    assert {p.name for p in runtime.iterdir()}==expected_files
    m=read(runtime/'manifest.json');assert m['dataset']==ds and not m['formal_accuracy']
    assert sha(runtime/'tape.sqlite')==m['tape_sha256']
    root=install/'super_lio';exe=root/'lib/super_lio'/('relocation_node' if mode=='MAP' else 'super_lio_node')
    src=root/'share/super_lio/config/livox_360.yaml'
    cfg=yaml.safe_load(src.read_text());p=cfg['/**']['ros__parameters']
    assert p['lio.ros.lidar_topic']=='/livox/lidar' and p['lio.ros.imu_topic']=='/livox/imu' and p['lio.sensor.lidar_type']==1
    # Native defaults, nominal built-in Livox extrinsic. Disable only extra map/output recording.
    p.update({'use_sim_time':True,'lio.map.save_map':False,'lio.output.map':False,'lio.output.dense':False,'lio.output.robot':False,'lio.relocation.update_map':map_update})
    seed_stamp={'D03':1787732221497510685,'D04':1694532829099839183}[ds]
    # Both modes use the same profile; only MAP receives the known seed/map.
    if mode=='MAP':
        assert sha(runtime/'map.pcd')==m['map_sha256'] and sha(runtime/'seed.json')==m['seed_sha256']
        seed=read(runtime/'seed.json');assert seed['stamp_ns']==seed_stamp and seed['frame']=='map'
        ext=np.array(p['lio.extrinsic.lidar_imu']);assert len(ext)==12
        # Source g_lidar_imu acts as T_imu_lidar (lidar points transformed to IMU).
        r_il=Rotation.from_matrix(ext[3:].reshape(3,3));r_ml=Rotation.from_quat(seed['pose_xyzw'][3:])
        r_mi=r_ml*r_il.inv();t_mi=np.array(seed['pose_xyzw'][:3])-r_mi.apply(ext[:3])
        yaw=float(r_mi.as_euler('ZYX',degrees=True)[0])
        # The ROS initialpose callback hardcodes z=0.2. Use documented constructor
        # config seed XYZ/yaw exactly once; native gravity estimates roll/pitch.
        p['lio.relocation.init_pose']=[*map(float,t_mi),0.0,0.0,yaw]
        p['lio.map.save_map_dir']='benchmark_map';p['lio.map.map_name']='map.pcd'
        fixed=install.parent/'src/upstream/src/super_lio/benchmark_map/map.pcd'
        assert fixed.is_file() and fixed.resolve()==(runtime/'map.pcd').resolve()
    params=out/'params.yaml';params.write_text(yaml.safe_dump(cfg))
    result=dict(stage='E06-B2-A-S3-pair',dataset=ds,mode=mode,seed_stamp_ns=seed_stamp,diagnostic_only=True,formal_accuracy=False,promotion=False,native_build_reused=True,map_access=mode=='MAP',reference_access=False,seed_access=mode=='MAP',seed_policy='one constructor XYZ/yaw seed converted from map_lidar to map_imu; native gravity tilt' if mode=='MAP' else 'none',manifest_sha256=sha(runtime/'manifest.json'),tape_sha256=m['tape_sha256'],native_binary_sha256=sha(exe),upstream_config_sha256=sha(src),input_imu_units='raw; native initial mean norm scaling, no adapter scale',extrinsic_policy='native livox_360 nominal, dataset-specific survey pending',native_output_semantics='T_world_imu; /lio/odom header from native state, no rewrite',complete=False,counts={'/livox/imu':0,'/livox/lidar':0})
    if requested_profile in ('MAP_OFF','MAP_ON'):
        result.update(stage='E06-B2-E5-G6-S3',profile=requested_profile,map_update_requested=map_update,save_map_requested=False,working_map_policy='native online ivox insert after 100-call delay' if map_update else 'fixed prior-map ivox',prior_map_sha256=m['map_sha256'],seed_sha256=m['seed_sha256'])
    rows=[];imu_rows=[];sent=[];resources=[];stream_hash=hashlib.sha256()
    def save():(out/'receipt.json').write_text(json.dumps(result,indent=2)+'\n')
    save()
    log=(out/'native.log').open('w')
    proc=subprocess.Popen([str(exe),'--ros-args','--params-file',str(params.resolve())],stdout=log,stderr=subprocess.STDOUT,start_new_session=True,cwd=out)
    rclpy.init();node=rclpy.create_node('e06_s3_driver')
    cloud=node.create_publisher(CustomMsg,'/livox/lidar',QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT))
    imu=node.create_publisher(Imu,'/livox/imu',QoSProfile(depth=500,reliability=ReliabilityPolicy.BEST_EFFORT))
    clock=node.create_publisher(Clock,'/clock',QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    def capture(msg,dst):
        pos=msg.pose.pose.position;q=msg.pose.pose.orientation
        v=[pos.x,pos.y,pos.z,q.x,q.y,q.z,q.w]
        dst.append(dict(stamp_ns=ns(msg.header.stamp),recv_mono_ns=time.monotonic_ns(),frame=msg.header.frame_id,child=msg.child_frame_id,pose=v if all(map(math.isfinite,v)) else None))
    node.create_subscription(Odometry,'/lio/odom',lambda msg:capture(msg,rows),100)
    node.create_subscription(Odometry,'/lio/imu/odom',lambda msg:capture(msg,imu_rows),2000)
    def pump(seconds=0.):
        until=time.monotonic()+seconds
        while True:
            if proc.poll() is not None:raise RuntimeError('native process failed '+str(proc.returncode))
            rclpy.spin_once(node,timeout_sec=max(0.,min(.005,until-time.monotonic())))
            if time.monotonic()>=until:break
    def clk(t):
        c=Clock();c.clock.sec=int(t//10**9);c.clock.nanosec=int(t%10**9);clock.publish(c)
    def sample():
        try:
            path=Path('/proc')/str(proc.pid)
            status={l.split(':')[0]:l.split(':')[1].strip() for l in (path/'status').read_text().splitlines() if ':' in l}
            ticks=(path/'stat').read_text().rsplit(')',1)[1].split()
            resources.append(dict(mono_ns=time.monotonic_ns(),rss_kib=int(status['VmRSS'].split()[0]),hwm_kib=int(status['VmHWM'].split()[0]),threads=int(status['Threads']),cpu_ticks=int(ticks[11])+int(ticks[12])))
        except (OSError,KeyError):pass
    try:
        with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            deadline=time.monotonic()+25
            while not (cloud.get_subscription_count() and imu.get_subscription_count()):
                pump(.05)
                if time.monotonic()>deadline:raise TimeoutError('S3 input subscriptions missing')
            candidates=list(db.execute("SELECT stamp_ns FROM packets WHERE topic='/livox/lidar' AND stamp_ns BETWEEN ? AND ?",(seed_stamp-1000,seed_stamp+1000)))
            assert len(candidates)==1,candidates
            cutoff=int(candidates[0][0]);result['start_custom_stamp_ns']=cutoff
            filt=" WHERE topic IN ('/livox/lidar','/livox/imu') AND stamp_ns>=?"
            expected=dict(db.execute("SELECT topic,count(*) FROM packets"+filt+" GROUP BY topic",(cutoff,)))
            result['expected_counts']=expected
            first=int(db.execute("SELECT MIN(bag_ns) FROM packets"+filt,(cutoff,)).fetchone()[0])
            clk(first);pump(.2);t0=time.monotonic_ns();result['schedule_mono_ns']=t0;result['first_bag_ns']=first
            next_sample=t0
            for topic,t,bag,data in db.execute("SELECT topic,stamp_ns,bag_ns,data FROM packets"+filt+" ORDER BY seq",(cutoff,)):
                stream_hash.update(topic.encode()+struct.pack("<qq",t,bag))
                target=t0+bag-first
                while time.monotonic_ns()<target:pump(max(0.,min(.005,(target-time.monotonic_ns())/1e9)))
                clk(bag);pump()
                if result['counts'][topic]==0:
                    msg=deserialize_message(data,CustomMsg if topic=='/livox/lidar' else Imu)
                    assert ns(msg.header.stamp)==t
                    if topic=='/livox/lidar':
                        assert msg.point_num==len(msg.points) and msg.point_num>0
                        result['first_lidar_schema']=dict(frame=msg.header.frame_id,point_num=msg.point_num,timebase=msg.timebase,first_offset_ns=msg.points[0].offset_time,last_offset_ns=msg.points[-1].offset_time)
                    else:result['first_imu_frame']=msg.header.frame_id
                tm=time.monotonic_ns()
                if topic=='/livox/lidar':
                    cloud.publish(data);sent.append([t,bag,tm,target])
                else:imu.publish(data)
                result['counts'][topic]+=1
                if time.monotonic_ns()>=next_sample:sample();next_sample=time.monotonic_ns()+250_000_000
                pump()
            result['playback_wall_s']=(time.monotonic_ns()-t0)/1e9
            for _ in range(80):pump(.25);sample()
        assert result['counts']==result['expected_counts']
        valid=[x for x in rows if x['pose'] is not None and x['frame']=='world' and x['stamp_ns']>0]
        result['complete']=True
        result['smoke_pass']=len({x['stamp_ns'] for x in valid})>=3 and all(x['pose'] is not None for x in rows)
        if mode=='MAP':result['map_unchanged']=sha(runtime/'map.pcd')==m['map_sha256'];result['smoke_pass'] &= result['map_unchanged']
        assert result['smoke_pass'],'not enough finite native lidar-rate odometry'
    except BaseException as exc:
        result['failure']=dict(type=type(exc).__name__,message=str(exc));raise
    finally:
        for filename,data in [('lio-odom.jsonl',rows),('imu-odom.jsonl',imu_rows),('resources.jsonl',resources)]:
            (out/filename).write_text(''.join(json.dumps(x)+'\n' for x in data))
        with (out/'cloud-sends.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','bag_ns','sent_mono_ns','target_mono_ns']);w.writerows(sent)
        result.update(lio_outputs=len(rows),imu_outputs=len(imu_rows),lio_unique_stamps=len({x['stamp_ns'] for x in rows}),lio_stamp_noninc=sum(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(rows,rows[1:])),lio_first_stamp_ns=rows[0]['stamp_ns'] if rows else None,lio_last_stamp_ns=rows[-1]['stamp_ns'] if rows else None,lio_frames=sorted({x['frame'] for x in rows}),rss_hwm_kib=max((x['hwm_kib'] for x in resources),default=0),cpu_s=resources[-1]['cpu_ticks']/os.sysconf('SC_CLK_TCK') if resources else None)
        result['stream_sha256']=stream_hash.hexdigest()
        if mode=='MAP':result['map_unchanged']=sha(runtime/'map.pcd')==m['map_sha256']
        save();node.destroy_node();rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        log.close()
        if requested_profile in ('MAP_OFF','MAP_ON'):
            raw_log=(out/'native.log').read_text(errors='replace')
            delay=[int(v) for v in re.findall(r'Update map Delay:\s*(\d+)\s*%',raw_log)]
            timing=re.findall(r'\[UpdateMap\].*?average time usage:\s*([0-9.eE+-]+)\s*ms\s*,\s*called times:\s*(\d+)',raw_log)
            result.update(prior_map_file_unchanged=sha(runtime/'map.pcd')==m['map_sha256'], native_exit_code=proc.returncode, map_update_delay_trace=delay,map_update_delay_complete=(delay==list(range(1,101))),native_update_timing=[dict(mean_ms=float(v),calls=int(n)) for v,n in timing],map_insert_count_observed=False,native_log_sha256=sha(out/'native.log'),params_sha256=sha(params),pose_sha256={name:sha(out/name) for name in ('lio-odom.jsonl','imu-odom.jsonl','cloud-sends.csv','resources.jsonl')})
            save()
    print(result)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(lambda x:Path(x).resolve(),sys.argv[3:]))
