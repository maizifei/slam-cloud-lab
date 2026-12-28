"""Native Lightning continuous initialized TF output; immutable tiles, no reference runtime."""
import csv,json,math,os,signal,sqlite3,subprocess,sys,time,hashlib,struct
import numpy as np
from pathlib import Path
import yaml
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from e06_b2a_s2_map import snapshot
from rosgraph_msgs.msg import Clock
from livox_ros_driver2.msg import CustomMsg
from prepare import read
from e06_tape import sha

def ns(s):return int(s.sec)*1_000_000_000+int(s.nanosec)

def main(ds,runtime,install,tile_artifact,out):
    out.mkdir(parents=True,exist_ok=True)
    assert {p.name for p in runtime.iterdir()}=={'tape.sqlite','manifest.json','seed.json'}
    m=read(runtime/'manifest.json');assert m['dataset']==ds and not m['formal_accuracy']
    assert sha(runtime/'tape.sqlite')==m['tape_sha256'] and sha(runtime/'seed.json')==m['seed_sha256']
    mr=read(tile_artifact/'receipt.json');tiles=tile_artifact/'tiles'
    assert mr['dataset']==ds and mr['native_loader_ok'] and mr['tiles_unchanged'] and mr['source_map_sha256']==m['map_sha256']
    before={'index.txt':mr['index_sha256'],**{str(t['id'])+'.pcd':t['sha256'] for t in mr['tiles']}}
    assert snapshot(tiles)==before
    for f in tiles.iterdir():f.chmod(0o444)
    tiles.chmod(0o555)
    root=install/'lightning/lib/lightning';exe=root/'run_loc_online'
    src=root/'config/default_livox.yaml';cfg=yaml.safe_load(src.read_text())
    assert cfg['common']['livox_lidar_topic']=='/livox/lidar' and cfg['common']['imu_topic']=='/livox/imu'
    cfg['system'].update(dict(with_ui=False,with_2dui=False,with_g2p5=False,map_path=str(tiles),pub_tf=True,with_loop_closing=False,enable_lidar_loc_rviz=False,evaluation=False))
    cfg['maps'].update(dict(load_dyn_cloud=False,save_dyn_when_quit=False,save_dyn_when_unload=False,with_dyn_area=False,delete_when_unload=False))
    cfg['lidar_loc'].update(dict(update_dynamic_cloud=False,init_with_fp=False,enable_dynamic_polygon=False))
    # Native localizer matches the scan from GetProjCloud; PGO also consumes IMU poses.
    # Use the same nominal extrinsic as B2-A, report lidar and IMU interpretations separately.
    cfg['fasterlio'].update(dict(extrinsic_T=[-.011,-.02329,.04412],extrinsic_R=[1.,0.,0.,0.,1.,0.,0.,0.,1.],extrinsic_est_en=False))
    seed_stamp={'D03':1787732221497510685,'D04':1694532829099839183}[ds]
    seed=read(runtime/'seed.json');assert seed['stamp_ns']==seed_stamp and seed['frame']=='map'
    v=seed['pose_xyzw'];assert len(v)==7 and all(map(math.isfinite,v))
    seed_file=out/'seed.txt';seed_file.write_text(' '.join(format(float(x),'.17g') for x in v)+'\n')
    params=out/'params.yaml';params.write_text(yaml.safe_dump(cfg))
    result=dict(stage='E06-B2-B-S2',dataset=ds,seed_stamp_ns=seed_stamp,diagnostic_only=True,formal_accuracy=False,promotion=False,map_access=True,reference_access=False,seed_policy='single T_map_lidar seed into native SetInitPose, no later pose inputs',manifest_sha256=sha(runtime/'manifest.json'),tape_sha256=m['tape_sha256'],native_binary_sha256=sha(exe),upstream_config_sha256=sha(src),input_imu_units='raw; Lightning native scaling',extrinsic_policy='same nominal T_imu_lidar as B2-A, not surveyed',native_output_semantics='native valid TF map->base_link; scan pose vs propagated body interpretation audited separately',complete=False,counts={'/livox/imu':0,'/livox/lidar':0})
    rows=[];sent=[];resources=[];stream_hash=hashlib.sha256()
    def save():(out/'receipt.json').write_text(json.dumps(result,indent=2)+'\n')
    save()
    log=(out/'native.log').open('w')
    proc=subprocess.Popen([str(exe),'--config='+str(params),'--seed_file='+str(seed_file)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True,cwd=out)
    rclpy.init();node=rclpy.create_node('e06_s2_driver')
    cloud=node.create_publisher(CustomMsg,'/livox/lidar',QoSProfile(depth=30,reliability=ReliabilityPolicy.RELIABLE))
    imu=node.create_publisher(Imu,'/livox/imu',QoSProfile(depth=500,reliability=ReliabilityPolicy.RELIABLE))
    clock=node.create_publisher(Clock,'/clock',QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE))
    def capture(msg):
        for tr in msg.transforms:
            pos=tr.transform.translation;q=tr.transform.rotation
            v=[pos.x,pos.y,pos.z,q.x,q.y,q.z,q.w]
            rows.append(dict(stamp_ns=ns(tr.header.stamp),recv_mono_ns=time.monotonic_ns(),frame=tr.header.frame_id,child=tr.child_frame_id,pose=v if all(map(math.isfinite,v)) and abs(np.linalg.norm(v[3:])-1)<.01 else None))
    node.create_subscription(TFMessage,'/tf',capture,2000)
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
            deadline=time.monotonic()+120
            while not (cloud.get_subscription_count() and imu.get_subscription_count() and "Set initial pose is:" in (out/"native.log").read_text(errors="replace")):
                pump(.05)
                if time.monotonic()>deadline:raise TimeoutError('S2 input subscriptions missing')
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
        valid=[x for x in rows if x['pose'] is not None and x['frame']=='map' and x['child']=='base_link' and x['stamp_ns']>0]
        result['complete']=True
        result['smoke_pass']=len({x['stamp_ns'] for x in valid})>=3 and all(x['pose'] is not None for x in rows)
        result['tiles_unchanged']=snapshot(tiles)==before
        result['smoke_pass'] &= result['tiles_unchanged']
        # A clean full transport with zero valid TF is a legitimate algorithm failure.
    except BaseException as exc:
        result['failure']=dict(type=type(exc).__name__,message=str(exc));raise
    finally:
        for filename,data in [('tf.jsonl',rows),('resources.jsonl',resources)]:
            (out/filename).write_text(''.join(json.dumps(x)+'\n' for x in data))
        with (out/'cloud-sends.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','bag_ns','sent_mono_ns','target_mono_ns']);w.writerows(sent)
        result.update(tf_outputs=len(rows),unique_stamps=len({x['stamp_ns'] for x in rows}),tf_stamp_noninc=sum(a['stamp_ns']>=b['stamp_ns'] for a,b in zip(rows,rows[1:])),frames=sorted({(x['frame'],x['child']) for x in rows}),rss_hwm_kib=max((x['hwm_kib'] for x in resources),default=0),cpu_s=resources[-1]['cpu_ticks']/os.sysconf('SC_CLK_TCK') if resources else None)
        result['stream_sha256']=stream_hash.hexdigest()
        result['tiles_unchanged']=snapshot(tiles)==before
        seed_file.unlink(missing_ok=True)
        save();node.destroy_node();rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        log.close()
        result["native_exit_code"]=proc.returncode
        result["tiles_unchanged"]=snapshot(tiles)==before
        save()
    print(result)
    assert result["complete"] and result["tiles_unchanged"]
if __name__=='__main__':main(sys.argv[1],*map(lambda x:Path(x).resolve(),sys.argv[2:]))

