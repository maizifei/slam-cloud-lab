"""Native R2 ROS online replay, one known seed, original bag pacing, isolated evaluator."""
import csv,hashlib,json,os,sqlite3,threading,time
from pathlib import Path
from e06_b2e4b2_online_probe import sha,read,write
CLIP='b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'
def ns(t):return int(t.sec)*10**9+int(t.nanosec)
def replay(rt,out,p):
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2,Imu
    from rosgraph_msgs.msg import Clock
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from glim_localization_msgs.msg import LocalizationStatus
    from glim_localization_msgs.srv import Initialize
    assert {f.name for f in rt.iterdir()}=={'map.pcd','tape.sqlite','seed.json','manifest.json'}
    full=os.environ.get('E06_LONG_PROFILE')=='FULL_CATALOG'
    if full:
        from e06_b2e5b_runtime import verify_runtime
        verify_runtime('D04',rt)
    else:assert sha(rt/'manifest.json')==CLIP
    m=read(rt/'manifest.json');s=read(rt/'seed.json');assert m['dataset']=='D04' and s['frame']=='map' and s['base_frame']=='livox_frame'
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(rt/f)==m[k]
    profile=os.environ.get('E06_GLIM_PACING_PROFILE','')
    rates={'HALF':(1,2),'ONE':(1,1),'DOUBLE':(2,1)}
    num,den=rates[profile] if profile else (1,1)
    r=dict(stage='E06-B2-E5-E1' if full else ('E06-B2-E4-B4-A' if profile else 'E06-B2-E4-B3'),method='S5',dataset='D04',source_manifest_sha256=sha(rt/'manifest.json'),source_map_sha256=m['map_sha256'],
        seed_sha256=m['seed_sha256'],seed_stamp_ns=s['stamp_ns'],seed_bag_ns=s['bag_ns'],rate=num/den,pacing_profile=profile or 'ONE',seed_calls=0,
        complete=False,reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False,
        qualification='ROS native paced bag-arrival replay, original CDR and headers, one external seed, no external LIO; ROS pose base frame')
    if full:
        assert not profile and m['s1_cloud_topic']=='/livox/points'
        r['catalog_sha256']=m['catalog_sha256']
    recovery=os.environ.get('E06_GLIM_RECOVERY_PROFILE','')
    plan={};events=[];attempted=set()
    if recovery:
        from e06_b2e5e2_recovery import PROFILES,candidate
        from e06_b2e5d2_causal import from_full
        assert full and recovery in PROFILES
        with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            queries=list(db.execute("SELECT stamp_ns,bag_ns FROM packets WHERE topic='/livox/points' AND stamp_ns>=? ORDER BY seq",(s['stamp_ns'],)))
        plan,miss,src=from_full('D04',Path(os.environ['E06_RECOVERY_LIO']),Path(os.environ['E06_RECOVERY_AUDIT']),m,queries)
        (out/'recovery-plan.jsonl').write_text(''.join(json.dumps(v)+'\n' for v in plan.values()))
        r.update(stage='E06-B2-E5-E2',recovery_profile=recovery,recovery_plan_sha256=sha(out/'recovery-plan.jsonl'),recovery_input_missing=len(miss),
            qualification='only native LOST, previously received TRACKING pose, 5s anchor, bounded causal LIO delta; max four resets, no truth; HOLD is motion-free ablation')
    write(out/'replay-receipt.json',r)
    rclpy.init();node=Node('e06_paced_driver')
    reli=lambda d:QoSProfile(depth=d,reliability=ReliabilityPolicy.RELIABLE)
    best=lambda d:QoSProfile(depth=d,reliability=ReliabilityPolicy.BEST_EFFORT)
    pubp=node.create_publisher(PointCloud2,'/benchmark/points',reli(10))
    pubi=node.create_publisher(Imu,'/benchmark/imu',reli(1000))
    clock=node.create_publisher(Clock,'/clock',best(10))
    poses=[];statuses=[];sends=[];counts={'/livox/imu':0,'/livox/points':0};first=last=None
    def pose(m):
        t=time.monotonic_ns();v=m.pose.pose
        poses.append([ns(m.header.stamp),t,m.header.frame_id,v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w])
    def status(m):
        statuses.append([ns(m.header.stamp),time.monotonic_ns(),m.state,m.reset_count,m.last_reset_reason,m.init_search,m.first_pose_wait_drops,m.processing_time,m.inlier_ratio,m.residual,m.input_backlog_drops,m.frames_without_gyro])
    node.create_subscription(PoseWithCovarianceStamped,'/glim_localization/pose',pose,best(1000))
    node.create_subscription(LocalizationStatus,'/glim_localization/status',status,best(1000))
    cli=node.create_client(Initialize,'/glim_localization/initialize')
    ex=SingleThreadedExecutor();ex.add_node(node);thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
    try:
        end=time.monotonic()+30
        while pubp.get_subscription_count()==0 or pubi.get_subscription_count()==0 or node.count_publishers('/glim_localization/pose')==0 or not cli.service_is_ready():
            assert p.poll() is None and time.monotonic()<end,'online discovery timeout';time.sleep(.1)
        req=Initialize.Request();req.pose.header.frame_id='map';req.global_search=False
        vals=s['pose_xyzw'];pos=req.pose.pose.pose.position;q=req.pose.pose.pose.orientation
        pos.x,pos.y,pos.z=vals[:3];q.x,q.y,q.z,q.w=vals[3:]
        req.pose.header.stamp.sec=0;req.pose.header.stamp.nanosec=0 # documented apply at next cloud
        fut=cli.call_async(req);r['seed_calls']=1
        end=time.monotonic()+20
        while not fut.done():
            assert p.poll() is None and time.monotonic()<end,'initialize timeout';time.sleep(.02)
        res=fut.result();r.update(seed_accepted=bool(res.success),seed_response=str(res.message),seed_pose_xyzw=vals)
        write(out/'replay-receipt.json',r);assert res.success,'known seed not accepted'
        with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            for topic,stamp,arrival,data in db.execute("SELECT topic,stamp_ns,bag_ns,data FROM packets WHERE topic IN ('/livox/points','/livox/imu') ORDER BY seq"):
                if topic=='/livox/points' and (stamp<s['stamp_ns'] or arrival<s['bag_ns']):continue
                assert p.poll() is None,'native process exited'
                if first is None:first=arrival;t0=time.monotonic_ns()+200_000_000
                assert last is None or arrival>=last;last=arrival;target=t0+(arrival-first)*den//num
                msg=deserialize_message(data,Imu if topic=='/livox/imu' else PointCloud2)
                assert ns(msg.header.stamp)==stamp
                while time.monotonic_ns()<target:
                    time.sleep(max(0,min(.002,(target-time.monotonic_ns())/1e9)))
                c=Clock();c.clock.sec=arrival//10**9;c.clock.nanosec=arrival%10**9;clock.publish(c)
                # Reinit only before sending this actual cloud. Do not request global_search
                # or change sensor time. Only callbacks available at scheduled release.
                if recovery and topic=='/livox/points' and len(events)<4:
                    cand=candidate(recovery,stamp,target,plan,list(poses),list(statuses),sends)
                    if cand and cand['lost_reset_count'] not in attempted:
                        attempted.add(cand['lost_reset_count'])
                        rr=Initialize.Request();rr.pose.header.frame_id='map';rr.global_search=False
                        v=cand['seed_pose'];pos=rr.pose.pose.pose.position;q=rr.pose.pose.pose.orientation
                        pos.x,pos.y,pos.z=v[:3];q.x,q.y,q.z,q.w=v[3:]
                        rr.pose.header.stamp.sec=stamp//10**9;rr.pose.header.stamp.nanosec=stamp%10**9
                        cand['request_mono_ns']=time.monotonic_ns();fut=cli.call_async(rr)
                        end=time.monotonic()+2
                        while not fut.done() and time.monotonic()<end and p.poll() is None:time.sleep(.005)
                        res=fut.result() if fut.done() else None
                        cand.update(response_mono_ns=time.monotonic_ns(),accepted=bool(res and res.success),response=str(res.message) if res else 'timeout')
                        events.append(cand)
                        print('E5-E2 recovery',cand['query_ns'],cand['profile'],cand['delta_m'],cand['delta_deg'],cand['accepted'],flush=True)
                sent=time.monotonic_ns()
                if topic=='/livox/imu':pubi.publish(msg) # node's pinned acc_scale handles g -> SI
                else:
                    assert msg.header.frame_id=='livox_frame';pubp.publish(msg);sends.append([stamp,arrival,target,sent])
                counts[topic]+=1
            assert sends and sends[0][0]==s['stamp_ns'] and counts['/livox/imu']==m['counts']['/livox/imu']
        # Fixed drain; do not advance the bag clock or reinitialize.
        time.sleep(3.0)
        r.update(complete=p.poll() is None,raw_imu_count=counts['/livox/imu'],sent_cloud_count=len(sends))
        if p.poll() is None:
            stat=Path(f'/proc/{p.pid}/stat').read_text().rsplit(')',1)[1].split()
            status_text=Path(f'/proc/{p.pid}/status').read_text()
            hwm=next((int(x.split()[1]) for x in status_text.splitlines() if x.startswith('VmHWM:')),None)
            r['resources']=dict(native_cpu_ticks=int(stat[11])+int(stat[12]),clock_ticks_per_sec=os.sysconf('SC_CLK_TCK'),native_rss_hwm_kib=hwm,wall_s=(time.monotonic_ns()-t0)/1e9,scope='native ROS node only; CPU includes init; wall includes fixed 3s drain; excludes replay Python')
    finally:
        ex.shutdown(timeout_sec=3);thread.join(timeout=3);node.destroy_node();rclpy.shutdown()
        for fn,header,rows in [('cloud-sends.csv',['stamp_ns','bag_ns','release_ns','send_ns'],sends),
             ('poses.csv',['stamp_ns','receive_ns','frame_id','x','y','z','qx','qy','qz','qw'],poses),
             ('status.csv',['stamp_ns','receive_ns','state','reset_count','last_reset_reason','init_search','first_pose_wait_drops','processing_time','inlier_ratio','residual','input_backlog_drops','frames_without_gyro'],statuses)]:
            with (out/fn).open('w') as f:w=csv.writer(f);w.writerow(header);w.writerows(rows)
            r[fn+'_sha256']=sha(out/fn)
        if recovery:
            (out/'recovery-events.jsonl').write_text(''.join(json.dumps(v,allow_nan=False)+'\n' for v in events))
            r.update(recovery_attempts=len(events),recovery_accepted=sum(v['accepted'] for v in events),recovery_events_sha256=sha(out/'recovery-events.jsonl'))
        r.update(pose_rows=len(poses),status_rows=len(statuses),published_counts=counts)
        write(out/'replay-receipt.json',r)
    assert r['complete'] and poses,'no usable live poses; retain receipts'


