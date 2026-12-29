"""Map-3-A live matcher + original GNSS sidecar + unchanged HF binary.
Pinned Map-2 online replay loop, with GNSS endpoint and CDR provenance added.
No archived map measurement, truth, or HF feedback used by matcher.
"""
import collections as C
from concurrent.futures import ThreadPoolExecutor
import base64,hashlib,json,os,shutil,signal,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'map2a1'))
from matcher import g,estimate,selftest
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map1c3b2'))
import plan as p
sys.path.insert(0,str(U/'p3ar1'))
import receipt
IMU,LIO,MAP,ANCHOR,GNSS=p.IMU,p.LIO,p.MAP,p.ANCHOR,p.GNSS
SCAN='/map2/deskewed_imu_cloud'
SPECS={IMU:'sensor_msgs/msg/Imu',LIO:'nav_msgs/msg/Odometry',ANCHOR:'nav_msgs/msg/Odometry',SCAN:'sensor_msgs/msg/PointCloud2',GNSS:'sensor_msgs/msg/NavSatFix'}
P=p.read(U/'map1c3b3/LOCAL_PLAN.json')
BOOT=p.read(U/'map1c2b/M_SOURCE_PREFLIGHT.json')
B1=p.read(U/'map1c2b/B1_CI_REPORT.json')
A=np.array(B1['T_map_recorded_lio'])
def sha(b):return hashlib.sha256(b).hexdigest()
def epoch(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def stamp(m,t):m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9
def pose(m):
    v=m.pose.pose;return g.pose([v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w])
def odom(t,T,anchor=False):
    from nav_msgs.msg import Odometry
    m=Odometry();stamp(m,t);m.header.frame_id='prior_map';m.child_frame_id='imu'
    m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
    m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
    if not anchor:
        for k in range(6):m.pose.covariance[7*k]=.25 if k<3 else .04
    return m


def stop(proc):
    if proc is None:return None
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(35)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    return proc.returncode

def replay_native(o):
    import rclpy
    from rclpy.serialization import serialize_message
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Imu,PointCloud2,NavSatFix
    from nav_msgs.msg import Odometry
    from rosbag2_interfaces.srv import IsPaused,Resume
    o=o.resolve();d=o/'run';d.mkdir()
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());params=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    previous_output=params['output_dir'];params['output_dir']=str(d)
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));assert yaml.safe_load((o/'adapter.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']==str(d)
    p.write(o/'output-path-receipt.json',dict(previous_output_dir=previous_output,actual_output_dir=str(d),runtime_only=True))
    q=p.read(o/'bag-input.json');assert p.fingerprint(p.rows(o/'bag'))==q and set(q)==set(SPECS)
    roster=p.read(o/'roster.json');want={x['source_ns']:x for x in roster}
    mask=p.read(o/'map-availability.json') if (o/'map-availability.json').exists() else None
    masked=set(mask['masked_source_ns']) if mask else set()
    if mask:
        assert mask['stage']=='Map-3-B1-availability' and mask['source_time_only'] and not mask['query_truth_read']
        assert masked=={t for t in want if any(lo<=t<hi for lo,hi in mask['unavailable_windows_ns'])}
    g.ck(o/'map.pcd',g.LOCK['map_sha256'])
    map_path=o/'map.pcd';spatial=None
    if (o/'spatial-map.json').exists():
        spatial=p.read(o/'spatial-map.json')
        assert mask is None and spatial['stage'] in ('Map-3-C1-spatial-retention','Map-3-E1-coverage-retention','Map-3-F4-normal-retention') and not spatial['query_truth_read'] and not spatial['query_data_used_for_retention']
        assert spatial['original_map_sha256']==g.LOCK['map_sha256'] and spatial['all_coordinates_unchanged']
        map_path=o/'retained-map.pcd';g.ck(map_path,spatial['retained_map_sha256'])
    m=g.Map(map_path)
    sched=None
    if (o/'scheduler-config.json').exists():
        sys.path.insert(0,str(U/'map3d'))
        from scheduler import Scheduler,config,fix_data
        policy=p.read(o/'scheduler-config.json');assert policy==config(policy['case']) and mask is None
        assert (spatial['case'] if spatial else 'tiles-100')==policy['map_case']
        geo=p.read(o/'georef.json');assert params['antenna']==geo['antenna_in_imu_m']
        sched=Scheduler(policy['case'],geo,A)
    rclpy.init();node=Node('map2_online_matcher');pool=ThreadPoolExecutor(max_workers=1)
    imu=[];lios=[];scans=[];anchors=[];decisions={};pending={};seeds={};future=None;active=None
    def qos(depth):return QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE)
    pub=node.create_publisher(Odometry,MAP,qos(100))
    trace=(d/'producer.jsonl').open('w',buffering=1)
    sched_trace=(d/'scheduler.jsonl').open('w',buffering=1) if sched else None
    sched_seq=0
    def sched_record(kind,**fields):
        nonlocal sched_seq
        assert sched_trace is not None
        sched_trace.write(json.dumps(dict(seq=sched_seq,kind=kind,**fields),allow_nan=False)+'\n');sched_seq+=1
    def event(t,reason,**kw):
        assert t not in decisions
        z=dict(source_ns=t,reason=reason,imu_watermark_ns=imu[-1] if imu else None,**kw)
        decisions[t]=z;trace.write(json.dumps(z,allow_nan=False)+'\n')
    def onimu(msg):imu.append(epoch(msg))
    def onlio(msg):
        t=epoch(msg);assert msg.header.frame_id=='lio_world' and msg.child_frame_id=='imu'
        lios.append(t)
        if sched:
            T=pose(msg);sched.lio(t,T);sched_record('lio',source_ns=t,T_lio_imu=T.tolist())
            if t in want:seeds[t]=T
        elif t in want:seeds[t]=pose(msg)
    def ongnss(msg):
        t=epoch(msg);x=fix_data(msg)
        sched.gnss(t,x);sched_record('gnss',source_ns=t,data=x)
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
        scans.append(t)
        if t in masked:
            event(t,'map_unavailable',source_scan_sha256=x['scan_sha256'],availability_case=mask['case']);return
        pending[t]=(np.frombuffer(b,dtype='<f4').reshape(-1,3).astype(float),time.monotonic_ns())
    subs=[node.create_subscription(Imu,IMU,onimu,qos(512)),node.create_subscription(Odometry,LIO,onlio,qos(100)),
        node.create_subscription(Odometry,ANCHOR,onanchor,qos(100)),node.create_subscription(PointCloud2,SCAN,onscan,qos(100))]
    if sched:subs.append(node.create_subscription(NavSatFix,GNSS,ongnss,qos(100)))
    def work(x,T):
        began=time.monotonic_ns();out,stats=estimate(m,x,T);return out,stats,began,time.monotonic_ns()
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
                msg=odom(t,T);cdr=serialize_message(msg);pub.publish(cdr);event(t,'published',T_map_imu=T.tolist(),position_m=T[:3,3].tolist(),published_cdr_sha256=sha(cdr),published_cdr_b64=base64.b64encode(cdr).decode(),**kw)
            future=None;active=None
        for t in sorted(list(pending)):
            x,received=pending[t]
            if (imu and imu[-1]-t>400_000_000) or time.monotonic_ns()-received>400_000_000:
                event(t,'pending_deadline');del pending[t];continue
            if future is None and t in seeds and anchors==[P['bootstrap_ns']] and imu and imu[-1]>=t:
                seed=A@seeds[t]
                if sched:
                    ds=sched.decide(t);sched_record('decision',source_ns=t,imu_watermark_ns=imu[-1],decision=ds)
                    if not ds['attempt']:
                        event(t,'scheduled_skip',source_scan_sha256=want[t]['scan_sha256'],schedule=ds);del pending[t];continue
                active=(t,received,seed);future=pool.submit(work,x,seed);del pending[t];break
    def call(client,req):
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=8)
        assert f.done() and f.result() is not None
        return f.result()
    def endpoints():
        expected={IMU:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),LIO:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),
            ANCHOR:('rosbag2_player',{'rtk_hf_estimator','map2_online_matcher'}),SCAN:('rosbag2_player',{'map2_online_matcher'}),
            MAP:('map2_online_matcher',{'rtk_hf_estimator'}),GNSS:('rosbag2_player',{'rtk_hf_estimator'})}
        if sched:expected[GNSS][1].add('map2_online_matcher')
        out={};passed=True
        for k,(pn,sn) in expected.items():
            pp=node.get_publishers_info_by_topic(k);ss=node.get_subscriptions_info_by_topic(k)
            def row(e):return [e.node_name,e.topic_type,e.qos_profile.reliability.name,list(e.endpoint_gid)]
            out[k]=dict(pub=sorted(map(row,pp)),sub=sorted(map(row,ss)))
            passed &= len(pp)==1 and pp[0].node_name==pn and len(ss)==len(sn) and {z.node_name for z in ss}==sn and all(z.qos_profile.reliability==ReliabilityPolicy.RELIABLE for z in pp+ss)
        for k in ('/map/fixture_pose',):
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
            if sched:assert not sched.gt and not sched.lt and sched_seq==0
            p.write(o/'endpoints.json',dict(ready=True,gnss_physically_absent=False,gnss_expected=True,fixture_absent=True,topics=z))
            call(resume,Resume.Request());assert not call(paused,IsPaused.Request()).paused
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<740
                rclpy.spin_once(node,timeout_sec=.01);tick()
            assert player.returncode==0 and hf.poll() is None
            end=time.monotonic()+6
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01);tick()
            ex.update(player_exit=player.returncode,estimator_alive=True,wall_s=time.monotonic()-start)
    finally:
        stop(player);ex['estimator_exit']=stop(hf);pool.shutdown(wait=True)
        trace.close()
        if sched_trace:sched_trace.close()
        node.destroy_node();rclpy.shutdown()
        p.write(o/'execution.json',ex);p.write(o/'producer-callbacks.json',dict(imu=imu,lio=lios,scan=scans,anchor=anchors,pending=list(pending),inflight=active is not None))
    assert ex['estimator_exit']==0 and p.fingerprint(p.rows(o/'bag'))==q
    assert all((d/k).is_file() for k in ('adapter_summary.json','hf_local.tum','traj_online.txt','map_prior_decisions.csv','joint_gnss_lifecycle.csv'))
    g.ck(o/'map.pcd',g.LOCK['map_sha256'])
    if spatial:g.ck(map_path,spatial['retained_map_sha256'])



def prepare(o,prior):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message,deserialize_message
    from sensor_msgs.msg import NavSatFix
    from nav_msgs.msg import Odometry
    old=p.read(o/'bag-input.json');q=p.read(prior/'input.json');src=p.read(prior/'source.json')
    assert src['arm']=='G-anchor' and set(q)=={IMU,LIO,ANCHOR,GNSS}
    assert p.read(prior/'plan.json')==P and not src['map_rows'] and not src['query_truth_read']
    assert src['source_bootstrap']==BOOT and all(q[k]==old[k] for k in (IMU,LIO))
    data=list(p.rows(o/'bag'));assert p.fingerprint(data)==old and set(old)==set(SPECS)-{GNSS}
    anchor,= [r for r in data if r[0]==ANCHOR]
    assert anchor[1]==P['approval_ns'] and p.epoch(anchor[2])==P['bootstrap_ns']
    assert np.max(abs(pose(deserialize_message(anchor[2],Odometry))-np.array(BOOT['T_map_imu_at_bootstrap'])))<1e-8
    assert q[ANCHOR]['header_ns']==old[ANCHOR]['header_ns']
    # The prior recorded joint anchor has identical decoded pose but a different
    # CDR hash. Preserve the exact live-arm anchor bytes, not the older serialization.
    sx=[x for x in src['gnss_rows']]
    assert len(sx)==1124 and len(src['eligible_gnss_ns'])==1118
    prior_raw=list(p.rows(prior/'bag'));assert p.fingerprint(prior_raw)==q
    grow=[x for x in prior_raw if x[0]==GNSS]
    assert p.fingerprint(grow)[GNSS]==q[GNSS] and len(grow)==len(sx)
    for (_,delivery,b),x in zip(grow,sx):
        z=deserialize_message(b,NavSatFix)
        assert epoch(z)==int(x['source_ns']) and delivery==int(x['delivery_ns'])
        assert z.header.frame_id=='gnss_antenna' and z.status.status==0 and z.position_covariance_type==2
        assert [z.latitude,z.longitude,z.altitude]==x['lat_lon_h'] and list(z.position_covariance)==[.04,0.,0.,0.,.04,0.,0.,0.,.09]
    # Match decoded anchor of the old joint control, retain the original live CDR.
    old_anchor,=[x for x in prior_raw if x[0]==ANCHOR]
    assert old_anchor[1]==anchor[1] and np.max(abs(pose(deserialize_message(old_anchor[2],Odometry))-pose(deserialize_message(anchor[2],Odometry))))<1e-12
    data+=grow;priority={IMU:0,LIO:1,ANCHOR:2,GNSS:3,SCAN:4};data.sort(key=lambda x:(x[1],priority[x[0]]))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'joint-bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in SPECS.items():w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for n,t,b in data:w.write(n,b,t)
    del w
    assert list(p.rows(o/'joint-bag'))==data
    fp=p.fingerprint(data)
    assert all(fp[k]==old[k] for k in old) and fp[GNSS]==q[GNSS]
    shutil.rmtree(o/'bag');(o/'joint-bag').rename(o/'bag')
    p.write(o/'original-live-bag-input.json',old);p.write(o/'bag-input.json',fp)
    assert p.sha(o/'core.yaml')==p.sha(prior/'core.yaml')
    cp=yaml.safe_load((prior/'adapter.yaml').read_text());cfg=yaml.safe_load((o/'adapter.yaml').read_text());key='/rtk_hf_estimator'
    olda=cfg[key]['ros__parameters']['adapter'];newa=cp[key]['ros__parameters']['adapter']
    assert newa['enable_gnss'] and not newa['enable_map'] and newa['joint_map_enu_mode']=='anchor_only'
    expected=dict(olda,enable_gnss=True,joint_map_enu_mode='joint',joint_georef_sha256=newa['joint_georef_sha256'],joint_gnss_tape_sha256=newa['joint_gnss_tape_sha256'])
    newa.update(enable_map=True,map_recorded_prior_only=True,joint_map_enu_mode='joint',output_dir=olda['output_dir'])
    assert newa==expected
    cfg[key]['ros__parameters']['adapter']=expected
    assert cp==cfg
    (o/'adapter.yaml').write_text(yaml.safe_dump(cp))
    qos=yaml.safe_load((o/'qos.yaml').read_text());qos[GNSS]=yaml.safe_load((prior/'qos.yaml').read_text())[GNSS]
    (o/'qos.yaml').write_text(yaml.safe_dump(qos))
    shutil.copyfile(prior/'georef.json',o/'georef.json');shutil.copyfile(prior/'plan.json',o/'plan.json')
    assert p.sha(o/'georef.json')==newa['joint_georef_sha256']
    src.update(arm='J050',map_rows=[],live_matcher=True);p.write(o/'source.json',src)
    p.write(o/'joint-input.json',dict(stage='Map-3-A',native_sensor_scan_anchor_CDR_exact=True,gnss_CDR_exact_prior_g_anchor=True,
        prior_recorded_anchor_cdr_same=q[ANCHOR]==old[ANCHOR],live_anchor_measurement_preserved=True,only_gnss_added_to_live_bag=True,
        gnss_rows=len(sx),archived_map_pose_input=False,query_truth_read=False,promotion=False))
def replay(o,policy):
    global g,estimate
    selftest()
    base,old=g,estimate
    if policy!='K12':
        # Frozen previous experiment uses separate models; no feedback from HF/GNSS.
        sys.path.insert(0,str(U/'map2e'))
        from guard import GuardModels,solve_guard,POLICY
        from candidate import Models,solve
        class Proxy:
            def __getattr__(self,k):return getattr(base,k)
            def Map(self,path):
                m=GuardModels(path) if policy==POLICY else Models(path,policy)
                p.write(o/'map-model.json',m.stats());return m
        g=Proxy();estimate=solve_guard if policy==POLICY else solve
    try:replay_native(o)
    finally:g,estimate=base,old
def audit(o,policy):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    sys.path.insert(0,str(U/'map1c3b3'))
    import full as f
    d=o/'run';q=p.read(o/'bag-input.json');cb=p.read(o/'producer-callbacks.json');src=p.read(o/'source.json')
    roster=p.read(o/'roster.json');expected=[x['source_ns'] for x in roster]
    assert p.fingerprint(p.rows(o/'bag'))==q and cb['imu']==q[IMU]['header_ns'] and cb['lio']==q[LIO]['header_ns']
    assert cb['scan']==expected==q[SCAN]['header_ns'] and cb['anchor']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(x) for x in (d/'producer.jsonl').open()];assert len(rows)==len(expected)==562 and sorted(x['source_ns'] for x in rows)==expected
    sent=[x for x in rows if x['reason']=='published'];ts=[x['source_ns'] for x in sent];assert ts==sorted(set(ts))
    for x in sent:
        assert x['seed_lio_ns']==x['source_ns'] and 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400
        assert x['geometry']['reason']=='accepted'
        cdr=base64.b64decode(x['published_cdr_b64'],validate=True);assert sha(cdr)==x['published_cdr_sha256']
        msg=deserialize_message(cdr,Odometry);assert epoch(msg)==x['source_ns'] and msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu'
        assert np.max(abs(pose(msg)-np.array(x['T_map_imu'])))<1e-10 and list(msg.pose.covariance)==[.25 if i in (0,7,14) else .04 if i in (21,28,35) else 0. for i in range(36)]
        if policy=='K12-MS-guard' and x['geometry']['route']=='MS-fallback':
            assert x['geometry']['primary_reason']=='support' and x['geometry']['split']['passed']
    # Separate immutable bag receipts from actual publisher receipts. No fake bag delivery timestamp.
    inp={k:v for k,v in q.items() if k!=SCAN};inp[MAP]=dict(count=len(ts),header_ns=ts,
        producer_cdr_stream_sha256=sha(''.join(x['published_cdr_sha256'] for x in sent).encode()))
    p.write(o/'input.json',inp)
    src['map_rows']=[dict(source_ns=x['source_ns'],record=dict(measurement=dict(position_m=x['position_m']))) for x in sent]
    p.write(o/'source.json',src)
    f.s.audit(o);jr=p.read(o/'report.json');(o/'report.json').rename(o/'joint_contract.json')
    summary=p.read(d/'adapter_summary.json');buf,mx=f.factor_audit(d,summary)
    W,accepted,events,stats=f.map_audit(o,summary,buf,src,dict(P,clean_map_count=len(ts)))
    E=np.array(jr['T_enu_world']);assert np.max(abs(E-np.array(p.read(o/'georef.json')['T_enu_map'])@W))<1e-8
    tr=f.traj(d/'hf_local.tum');glob=f.traj(d/'traj_online.txt');lio=f.traj(d/'lio_local.tum')
    assert len(tr)>11000 and tr[-1,0]-tr[0,0]>P['full_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    assert len(lio)==5867 and summary['lio_submitted']==5864 and summary['global_samples']==len(glob) and glob[-1,0]>=tr[-1,0]-.2
    f.verify_global(tr,glob,E)
    life=f.s.csvrows(d/'joint_gnss_lifecycle.csv');gs=[int(x['source_ns']) for x in life if x['event']=='submit']
    assert [int(x['source_ns']) for x in life if x['event']=='recovery_wait']==P['recovery_wait_ns']
    assert summary['gnss_admitted']==1118 and summary['joint_input_rejected']==0 and summary['joint_terminal_rejected']==1
    assert len(gs)>=.98*1117 and set(gs).issubset(set(src['eligible_gnss_ns'][:-1])) and P['terminal_fix_ns'] not in gs
    gap=P['largest_fixed_gap'];a,b=gap['previous_source_ns'],gap['source_ns']
    assert not any(a<t<b for t in gs)
    rec=[t for t in gs if t>=b];assert rec and abs(rec[0]-(b+200_000_000))<=1000
    gapmaps=sum(a/1e9<float(x['epoch'])<b/1e9 for x in accepted)
    np.savetxt(o/'fixed_enu_base.tum',f.transformed(tr[np.searchsorted(tr[:,0],glob[:,0])],E),fmt='%.9f')
    def stat(v):
        v=np.asarray(v,float);return dict(n=len(v),p95=float(np.quantile(v,.95)),max=float(v.max()))
    steps=np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1);tm=tr[1:,0];recovery=steps[(tm>=b/1e9)&(tm<=b/1e9+5.)]
    assert len(recovery)>80
    report=dict(stage='Map-3-A',policy=policy,passed=True,source_identity=p.read(o/'joint-input.json'),T_map_world=W.tolist(),T_fixed_enu_world=E.tolist(),
        actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','GNSS_fixed','MapAbsolute')},map_events=events,map_innovation=stats,
        producer_published=len(sent),producer_decisions=dict(C.Counter(x['reason'] for x in rows)),map_factors_inside_largest_fixed_gap=gapmaps,
        graph_association_max_s=mx,gnss_lifecycle=jr['events'],gnss_innovation_m=jr['gnss_innovation_m'],first_postgap_factor_ns=rec[0],
        all_source_scans=len(expected),coverage_screen_pass=len(sent)>=.8*len(expected) and len(accepted)>=.9*len(sent) and len(accepted)>=.75*len(expected),
        compute_ms=stat([x['compute_ms'] for x in rows if 'compute_ms' in x]),source_age_ms=stat([x['source_age_ms'] for x in sent]),
        raw_step_m=stat(steps),postgap_first_5s_step_m=stat(recovery),online_map_matcher=True,hf_feedback=False,query_truth_read=False,
        formal_accuracy_admission=False,covariance_qualified=False,promotion=False)
    p.write(o/'JOINT-report.json',report);print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':
    mode,o,arg=sys.argv[1:]
    if mode=='prepare':prepare(Path(o),Path(arg))
    elif mode=='replay':replay(Path(o),arg)
    else:assert mode=='audit';audit(Path(o),arg)


