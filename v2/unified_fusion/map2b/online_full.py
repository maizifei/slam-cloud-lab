"""Map-2-B1: full sequence 1x ROS2 producer + exact B1 HF binary, GNSS physically absent.
Only deskewed source scans, received LIO, received IMU clocks and the prequalified
bootstrap anchor enter runtime; no archived map measurements or query truth.
"""
import collections as C
from concurrent.futures import ThreadPoolExecutor
import hashlib,json,os,shutil,signal,subprocess,sys,time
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
SPECS={IMU:'sensor_msgs/msg/Imu',LIO:'nav_msgs/msg/Odometry',ANCHOR:'nav_msgs/msg/Odometry',SCAN:'sensor_msgs/msg/PointCloud2'}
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

def prepare(assets,o):
    import rosbag2_py as rb
    from sensor_msgs.msg import PointCloud2,PointField
    from rclpy.serialization import serialize_message,deserialize_message
    from nav_msgs.msg import Odometry
    o.mkdir(parents=True)
    full=g.fetch('full',assets);query=g.fetch('query',assets)
    receipt.tree(receipt.read(U/'map1c3b3/ARTIFACT_LOCK.json')['shared'],assets/'shared')
    shared=assets/'shared';assert p.sha(shared/'shared_receipt.json')==P['source_receipt_sha256']
    assert p.read(shared/'m_source_verified.json')==BOOT and p.sha(U/'map1c2b/B1_CI_REPORT.json')==BOOT['anchor_b1_report_sha256']
    g.ck(full/'map.pcd',g.LOCK['map_sha256'])
    man=g.read(full/'manifest.json');assert man['source_sequence']=='construction_seq1' and not man['query_data_used_for_retention']
    q=g.read(query/'jobs.json');assert len(q['jobs'])==566 and not q['query_truth_read'] and not q['precomputed_seeds_included']
    raw=[x for x in p.rows(shared/'bag') if x[1]<=P['end_imu_ns']]
    assert set(x[0] for x in raw)=={IMU,LIO} and p.compact(p.fingerprint(raw))==P['imu_lio_fingerprints']
    liodelivery={p.epoch(b):r for n,r,b in raw if n==LIO}
    lio={p.epoch(b):b for n,r,b in raw if n==LIO}
    assert np.max(abs(A@pose(deserialize_message(lio[P['bootstrap_ns']],Odometry))-np.array(BOOT['T_map_imu_at_bootstrap'])))<1e-8
    data=raw+[(ANCHOR,P['approval_ns'],serialize_message(odom(P['bootstrap_ns'],np.array(BOOT['T_map_imu_at_bootstrap']),True)))]
    roster=[]
    for x in q['jobs']:
        assert set(x)=={'source_ns','release_ns','scan','scan_sha256'}
        t=int(x['source_ns']);r=int(x['release_ns'])
        if t<=P['approval_ns'] or r>P['end_imu_ns']-500_000_000:continue
        assert t in liodelivery and 0<=r-t<100_000_000 and abs(liodelivery[t]-r)<=10_000_000
        f=query/'scans'/x['scan'];g.ck(f,x['scan_sha256']);xyz=np.asarray(g.scan(f),dtype='<f4')
        z=PointCloud2();stamp(z,t);z.header.frame_id='imu';z.height=1;z.width=len(xyz)
        z.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
        z.point_step=12;z.row_step=12*z.width;z.is_bigendian=False;z.is_dense=True;z.data=xyz.tobytes()
        v=serialize_message(z);assert bytes(deserialize_message(v,PointCloud2).data)==xyz.tobytes()
        roster.append(dict(source_ns=t,release_ns=r,lio_delivery_ns=liodelivery[t],scan=x['scan'],scan_sha256=x['scan_sha256'],xyz_sha256=sha(xyz.tobytes()),point_count=len(xyz)))
        data.append((SCAN,r,v))
    assert len(roster)==562 and all(a['source_ns']<b['source_ns'] for a,b in zip(roster,roster[1:]))
    priority={IMU:0,LIO:1,ANCHOR:2,SCAN:3}
    data.sort(key=lambda x:(x[1],priority[x[0]]))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in SPECS.items():w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for n,r,b in data:w.write(n,b,r)
    del w
    assert list(p.rows(o/'bag'))==data
    q=p.fingerprint(data);p.write(o/'bag-input.json',q);p.write(o/'roster.json',roster)
    cfg=yaml.safe_load((shared/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    a.update(enable_gnss=False,enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,
        joint_map_enu_mode='off',map_b1_report_sha256=BOOT['anchor_b1_report_sha256'],output_dir=str((o/'run').resolve()))
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(shared/'core.yaml',o/'core.yaml')
    (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in SPECS}))
    shutil.copyfile(full/'map.pcd',o/'map.pcd');(o/'map.pcd').chmod(0o444)
    p.write(o/'prepare.json',dict(stage='Map-2-B1',roster_count=len(roster),sensor_CDR_exact=True,source_cloud_hashes_exact=True,
        scan_frame='imu',map_observation_topic_in_bag=False,prior_anchor_only=True,archived_map_pose_input=False,query_truth_read=False,promotion=False))

def stop(proc):
    if proc is None:return None
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(35)
        except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    return proc.returncode

def replay(o):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from sensor_msgs.msg import Imu,PointCloud2
    from nav_msgs.msg import Odometry
    from rosbag2_interfaces.srv import IsPaused,Resume
    o=o.resolve();d=o/'run';d.mkdir()
    q=p.read(o/'bag-input.json');assert p.fingerprint(p.rows(o/'bag'))==q and set(q)==set(SPECS)
    roster=p.read(o/'roster.json');want={x['source_ns']:x for x in roster}
    g.ck(o/'map.pcd',g.LOCK['map_sha256']);m=g.Map(o/'map.pcd')
    rclpy.init();node=Node('map2_online_matcher');pool=ThreadPoolExecutor(max_workers=1)
    imu=[];lios=[];scans=[];anchors=[];decisions={};pending={};seeds={};future=None;active=None
    def qos(depth):return QoSProfile(depth=depth,reliability=ReliabilityPolicy.RELIABLE)
    pub=node.create_publisher(Odometry,MAP,qos(100))
    trace=(d/'producer.jsonl').open('w',buffering=1)
    def event(t,reason,**kw):
        assert t not in decisions
        z=dict(source_ns=t,reason=reason,imu_watermark_ns=imu[-1] if imu else None,**kw)
        decisions[t]=z;trace.write(json.dumps(z,allow_nan=False)+'\n')
    def onimu(msg):imu.append(epoch(msg))
    def onlio(msg):
        t=epoch(msg);assert msg.header.frame_id=='lio_world' and msg.child_frame_id=='imu'
        lios.append(t)
        if t in want:seeds[t]=pose(msg)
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
                msg=odom(t,T);pub.publish(msg);event(t,'published',T_map_imu=T.tolist(),position_m=T[:3,3].tolist(),**kw)
            future=None;active=None
        for t in sorted(list(pending)):
            x,received=pending[t]
            if (imu and imu[-1]-t>400_000_000) or time.monotonic_ns()-received>400_000_000:
                event(t,'pending_deadline');del pending[t];continue
            if future is None and t in seeds and anchors==[P['bootstrap_ns']] and imu and imu[-1]>=t:
                seed=A@seeds[t];active=(t,received,seed);future=pool.submit(work,x,seed);del pending[t];break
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
                assert hf.poll() is None and time.monotonic()-start<740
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

def audit(o):
    sys.path.insert(0,str(U/'map1c3b3'))
    import full as f
    d=o/'run';q=p.read(o/'bag-input.json');cb=p.read(o/'producer-callbacks.json')
    roster=p.read(o/'roster.json');expected=[x['source_ns'] for x in roster]
    assert cb['imu']==q[IMU]['header_ns'] and cb['lio']==q[LIO]['header_ns'] and cb['scan']==expected==q[SCAN]['header_ns'] and cb['anchor']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(x) for x in (d/'producer.jsonl').read_text().splitlines()]
    assert sorted(x['source_ns'] for x in rows)==expected and len(rows)==len(expected)
    sent=[x for x in rows if x['reason']=='published'];ts=[x['source_ns'] for x in sent]
    assert ts==sorted(set(ts))
    for x in sent:
        assert x['seed_lio_ns']==x['source_ns'] and 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400 and x['geometry']['reason']=='accepted'
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns']
    summary=p.read(d/'adapter_summary.json')
    lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum')
    assert len(lio)==summary['lio_received']==q[LIO]['count'] and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    assert summary['lio_pending_at_shutdown']==0 and summary['lio_submitted']==5864
    assert all(summary[k]==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown'))
    assert not summary['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
    assert len(tr)>11000 and tr[-1,0]-tr[0,0]>P['full_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    buf,mx=f.factor_audit(d,summary)
    q[MAP]=dict(header_ns=ts);p.write(o/'input.json',q)
    plan=dict(P,clean_map_count=len(sent))
    src=dict(source_bootstrap=BOOT,map_rows=[dict(source_ns=x['source_ns'],record=dict(measurement=dict(position_m=x['position_m']))) for x in sent])
    A1,accepted,events,stats=f.map_audit(o,summary,buf,src,plan)
    def stat(k):
        v=[x[k] for x in rows if k in x];return dict(n=len(v),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v))) if v else None
    # Preserve integrity even when geometry/coverage screen fails. No tuning or
    # outcome-driven scan selection; 562 is the complete time-eligible roster.
    coverage=dict(producer_at_least_80pct=len(sent)>=.8*len(expected),
                  backend_at_least_90pct_of_published=len(accepted)>=.9*len(sent),
                  graph_at_least_75pct_of_all=len(accepted)>=.75*len(expected))
    coverage_screen_pass=all(coverage.values())
    report=dict(stage='Map-2-B1',passed=True,integrity_pass=True,coverage_screen_pass=coverage_screen_pass,coverage=coverage,expected_scans=len(expected),producer_published=len(sent),producer_decisions=dict(C.Counter(x['reason'] for x in rows)),
       actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','MapAbsolute','GNSS_fixed')},map_events=events,innovation=stats,graph_association_max_s=mx,
       compute_ms=stat('compute_ms'),callback_to_decision_ms=stat('callback_to_decision_ms'),source_age_ms=stat('source_age_ms'),
       T_map_world=A1.tolist(),hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),exact_callback_accounting=True,
       gnss_off=True,live_map_matcher=True,recorded_deskewed_cloud_and_LIO=True,prequalified_bootstrap_anchor=True,
       hf_feedback=False,query_truth_read=False,covariance_qualified=False,formal_accuracy_admission=False,promotion=False)
    p.write(o/'report.json',report);print(json.dumps(report,indent=2),flush=True)
    # An inadequate coverage screen is a scientific result, not a transport failure.
    # The score job is diagnostic only; no promotion when coverage is insufficient.
if __name__=='__main__':
    mode=sys.argv[1];selftest();{'prepare':prepare,'replay':replay,'audit':audit}[mode](*map(Path,sys.argv[2:]))
