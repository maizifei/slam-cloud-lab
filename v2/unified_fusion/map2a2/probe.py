"""Map-2-A2 isolated fault arm, derived from A1 replay with explicit five-epoch injections.
Do not use for deployment. Identical bag, matcher and adapter; only fault arm interventions.
"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'map2a1'))
from online import *
def fault_plan(roster):
    assert len(roster)==39
    # Fixed 0-based indices, intentionally separated; not selected by match quality.
    return [dict(index=i,source_ns=roster[i]['source_ns'],kind=k)
            for i,k in ((3,'no_overlap'),(10,'worker_delay'),(17,'missing_seed'),(24,'innovation'),(31,'duplicate'))]
def replay_probe(o):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Imu,PointCloud2
    from nav_msgs.msg import Odometry
    from rosbag2_interfaces.srv import IsPaused,Resume
    o=o.resolve();d=o/'run';d.mkdir()
    q=p.read(o/'bag-input.json');assert p.fingerprint(p.rows(o/'bag'))==q and set(q)==set(SPECS)
    roster=p.read(o/'roster.json');want={x['source_ns']:x for x in roster}
    faults=fault_plan(roster);p.write(o/'fault-plan.json',faults)
    kinds={x['source_ns']:x['kind'] for x in faults}
    g.ck(o/'map.pcd',g.LOCK['map_sha256']);m=g.Map(o/'map.pcd')
    rclpy.init();node=Node('map2_online_matcher');pool=ThreadPoolExecutor(max_workers=1)
    imu=[];lios=[];scans=[];anchors=[];decisions={};pending={};seeds={};future=None;active=None
    def qos(depth):return QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE)
    pub=node.create_publisher(Odometry,MAP,qos(100))
    trace=(d/'producer.jsonl').open('w',buffering=1)
    def event(t,reason,**kw):
        assert t not in decisions
        z=dict(source_ns=t,reason=reason,probe=kinds.get(t,'clean'),imu_watermark_ns=imu[-1] if imu else None,**kw)
        decisions[t]=z;trace.write(json.dumps(z,allow_nan=False)+'\n')
    def onimu(msg):imu.append(epoch(msg))
    def onlio(msg):
        t=epoch(msg);assert msg.header.frame_id=='lio_world' and msg.child_frame_id=='imu'
        lios.append(t)
        if t in want and kinds.get(t)!='missing_seed':seeds[t]=pose(msg)
    def onanchor(msg):
        t=epoch(msg);assert msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu' and t==P['bootstrap_ns']
        assert np.max(abs(pose(msg)-np.array(BOOT['T_map_imu_at_bootstrap'])))<1e-8
        anchors.append(t)
    def onscan(msg):
        t=epoch(msg);assert t in want and t not in scans and msg.header.frame_id=='imu'
        x=want[t];b=bytes(msg.data)
        assert msg.height==1 and msg.width==x['point_count'] and msg.point_step==12 and msg.row_step==len(b)==12*msg.width and not msg.is_bigendian
        assert [(z.name,z.offset,z.datatype,z.count) for z in msg.fields]==[('x',0,7,1),('y',4,7,1),('z',8,7,1)]
        assert sha(b)==x['xyz_sha256']
        scans.append(t);pending[t]=(np.frombuffer(b,dtype='<f4').reshape(-1,3).astype(float),time.monotonic_ns())
    subs=[node.create_subscription(Imu,IMU,onimu,qos(512)),node.create_subscription(Odometry,LIO,onlio,qos(100)),
        node.create_subscription(Odometry,ANCHOR,onanchor,qos(100)),node.create_subscription(PointCloud2,SCAN,onscan,qos(100))]
    def work(t,x,T):
        began=time.monotonic_ns()
        if kinds.get(t)=='no_overlap':
            x=x+np.array([1000.,0.,0.])
        if kinds.get(t)=='worker_delay':
            time.sleep(.48)
        out,stats=estimate(m,x,T);return out,stats,began,time.monotonic_ns()
    def tick():
        nonlocal future,active
        if future is not None and future.done():
            t,received,seed=active;T,s,begin,end=future.result();now=time.monotonic_ns();age=imu[-1]-t
            kw=dict(geometry=s,source_scan_sha256=want[t]['scan_sha256'],seed_lio_ns=t,seed_T_map_imu=seed.tolist(),
                received_monotonic_ns=received,work_begin_ns=begin,work_end_ns=end,decision_monotonic_ns=now,
                compute_ms=(end-begin)/1e6,callback_to_decision_ms=(now-received)/1e6,source_age_ms=age/1e6)
            if T is None:event(t,'geometry_reject',**kw)
            elif age<0 or age>400_000_000 or now-received>400_000_000:event(t,'deadline',**kw)
            else:
                kind=kinds.get(t,'clean');matched=T.copy()
                if kind=='innovation':
                    T=T.copy();T[:3,3]+=np.array([5.,0.,0.])
                msg=odom(t,T);pub.publish(msg);copies=1
                if kind=='duplicate':
                    pub.publish(msg);copies=2
                event(t,'probe_publish_innovation' if kind=='innovation' else 'published',
                      T_map_imu=T.tolist(),position_m=T[:3,3].tolist(),
                      matched_T_map_imu=matched.tolist(),publish_copies=copies,**kw)
            future=None;active=None
        for t in sorted(list(pending)):
            x,received=pending[t]
            if (imu and imu[-1]-t>400_000_000) or time.monotonic_ns()-received>400_000_000:
                event(t,'pending_deadline',exact_seed_available=t in seeds,callback_to_decision_ms=(time.monotonic_ns()-received)/1e6);del pending[t];continue
            if future is None and t in seeds and anchors==[P['bootstrap_ns']] and imu and imu[-1]>=t:
                seed=A@seeds[t];active=(t,received,seed);future=pool.submit(work,t,x,seed);del pending[t];break
    def call(client,req):
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=8)
        assert f.done() and f.result() is not None
        return f.result()
    def endpoints():
        expected={IMU:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),LIO:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),
            ANCHOR:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),SCAN:('rosbag2_player',{'map2_online_matcher'}),
            MAP:('map2_online_matcher',{'rtk_hf_estimator'})}
        out={};passed=True
        for k,(pn,sn) in expected.items():
            pp=node.get_publishers_info_by_topic(k);ss=node.get_subscriptions_info_by_topic(k)
            def row(e):return [e.node_name,e.topic_type,e.qos_profile.reliability.name,list(e.endpoint_gid)]
            out[k]=dict(pub=sorted(map(row,pp)),sub=sorted(map(row,ss)))
            passed &= len(pp)==1 and pp[0].node_name==pn and len(ss)==len(sn) and {z.node_name for z in ss}==sn and all(z.qos_profile.reliability==ReliabilityPolicy.RELIABLE for z in pp+ss)
        for k in (GNSS,'/map/fixture_pose','/rtk/fused_enu'):
            passed &= not node.get_publishers_info_by_topic(k) and not node.get_subscriptions_info_by_topic(k)
        return bool(passed),out
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    hf=player=None;ex={}
    try:
        with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(o/'core.yaml'),'--params-file',str(o/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(o/'bag'),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(o/'qos.yaml'),'--topics',*SPECS],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            paused=node.create_client(IsPaused,'/rosbag2_player/is_paused');resume=node.create_client(Resume,'/rosbag2_player/resume')
            start=time.monotonic();stable=None;prev=None
            while time.monotonic()-start<75:
                assert hf.poll() is None and player.poll() is None
                rclpy.spin_once(node,timeout_sec=.05);ok,z=endpoints()
                if ok and paused.service_is_ready() and resume.service_is_ready():
                    if z!=prev:stable=time.monotonic();prev=z
                    if time.monotonic()-stable>=4:break
                else:stable=None;prev=None
            else:raise RuntimeError('reliable graph readiness failed: '+str(z))
            assert not scans and not lios and not imu and not anchors and call(paused,IsPaused.Request()).paused
            p.write(o/'endpoints.json',dict(ready=True,gnss_physically_absent=True,fixture_absent=True,topics=z))
            call(resume,Resume.Request());assert not call(paused,IsPaused.Request()).paused
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<110
                rclpy.spin_once(node,timeout_sec=.01);tick()
            assert player.returncode==0 and hf.poll() is None
            end=time.monotonic()+6
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01);tick()
            ex.update(player_exit=player.returncode,estimator_alive=True,wall_s=time.monotonic()-start)
    finally:
        stop(player);ex['estimator_exit']=stop(hf);pool.shutdown(wait=True)
        trace.close();node.destroy_node();rclpy.shutdown()
        p.write(o/'execution.json',ex);p.write(o/'producer-callbacks.json',dict(imu=imu,lio=lios,scan=scans,anchor=anchors,pending=list(pending),inflight=active is not None))
    assert ex['estimator_exit']==0 and p.fingerprint(p.rows(o/'bag'))==q
    g.ck(o/'map.pcd',g.LOCK['map_sha256'])

