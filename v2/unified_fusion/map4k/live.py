"""Map-4K: causal HF feedback; native-body 1x ROS2 producer + frozen Map-4B3 HF binary, GNSS physically absent.
Only native body source scans, received LIO, received IMU clocks and the prequalified
bootstrap anchor enter runtime; no archived map measurements or query truth.
"""
import collections as C
from concurrent.futures import ThreadPoolExecutor
import hashlib,json,os,shutil,signal,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4g'))
import shared as sh
h,p=sh.h,sh.p
sys.path.insert(0,str(U/'map4c'))
from match import GuardModels,solve_guard
from audit import pose as matrix_pose
sys.path.insert(0,str(U/'map4i'))
from feedback import Feedback
from schedule import Schedule, audit as schedule_audit
IMU,LIO,MAP,ANCHOR,GNSS=p.IMU,p.LIO,p.MAP,p.ANCHOR,p.GNSS
SCAN='/map4/native_imu_cloud'
SPECS={IMU:'sensor_msgs/msg/Imu',LIO:'nav_msgs/msg/Odometry',ANCHOR:'nav_msgs/msg/Odometry',SCAN:'sensor_msgs/msg/PointCloud2'}
def sha(b):return hashlib.sha256(b).hexdigest()
def epoch(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def stamp(m,t):m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9
def pose(m):
    v=m.pose.pose;return matrix_pose([v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w])
def odom(t,T,anchor=False):
    from nav_msgs.msg import Odometry
    m=Odometry();stamp(m,t);m.header.frame_id='prior_map';m.child_frame_id='imu'
    m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
    m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
    if not anchor:
        for k in range(6):m.pose.covariance[7*k]=.25 if k<3 else .04
    return m

def prepare(ds,arm,shared,native,b2,map_path,o):
    import rosbag2_py as rb
    from sensor_msgs.msg import PointCloud2,PointField
    from rclpy.serialization import serialize_message,deserialize_message
    from nav_msgs.msg import Odometry
    o.mkdir(parents=True)
    z=sh.verify(shared);assert z['dataset']==ds and arm in z['arms']
    case=z['arms'][arm]['case'];rep=h.read(b2/'report.json');B=h.read(b2/'fixed-binding.json')
    assert rep['dataset']==ds and rep['map_case']==case and rep['no_reference_trajectory_access']
    assert rep['source_roster_sha256']==z['source_roster_sha256']==h.sha(native/'native-body-roster.json')
    assert h.sha(map_path)==rep['map_sha256']
    # Scope prior validation IDs to the previously qualified diagnostic anchor.
    # No actual old map measurements are copied into this prepared runtime.
    prev=h.read(shared/arm/'map-plan.json')
    P={k:prev[k] for k in ('bootstrap_ns','approval_ns','approval_delivery_ns','source_bootstrap','map_sha256','seed_id','validation_ids')}
    assert P['source_bootstrap']['anchor_b1_report_sha256']==h.sha(b2/'report.json') and P['map_sha256']==rep['map_sha256']
    assert P['bootstrap_ns']==B['seed_ns']
    BOOT=P['source_bootstrap'];raw=list(p.rows(shared/'H'/'bag'));q=h.read(shared/'H'/'input.json')
    assert set(q)=={IMU,LIO} and p.fingerprint(raw)==q
    liodelivery={p.epoch(b):d for n,d,b in raw if n==LIO}
    source=h.read(shared/'H'/'source-plan.json');r=h.read(native/'receipt.json')
    low=C.defaultdict(list);world=C.defaultdict(list)
    for x in map(json.loads,(native/'lio-odom.jsonl').open()):low[x['stamp_ns']].append(x)
    for x in map(json.loads,(native/'world-callbacks.jsonl').open()):world[x['stamp_ns']].append(x)
    # Only the prior seed and native source metadata are used here, never B2
    # rows.jsonl, causal acceptance or recorded MAP message bytes.
    data=raw+[(ANCHOR,P['approval_delivery_ns'],serialize_message(odom(P['bootstrap_ns'],np.array(BOOT['T_map_imu_at_bootstrap']),True)))]
    roster=[];why=C.Counter();seen=set();last=-1
    for x in h.read(native/'native-body-roster.json'):
        if not x['selected']:continue
        t=x['stamp_ns'];reason=None
        if t<=P['approval_ns']:reason='before_approval'
        elif not(x.get('same_epoch_causal_ros_pair') and x.get('published_world_xyz_byte_equal') and x['source_candidates']==1):reason='unqualified_native_source'
        elif x['uncompensated_tail_points']/x['points']>.2:reason='tail_gt_20pct'
        elif t not in liodelivery:reason='not_in_common_LIO'
        elif t<=last or t in seen:reason='nonmonotonic'
        else:
            l,=low[t];w,=world[t];avail=max(l['recv_mono_ns'],w['recv_mono_ns'])
            if avail<B['seed_available_mono_ns']:reason='before_seed_available'
            else:
                release=max(liodelivery[t],r['first_bag_ns']+avail-r['schedule_mono_ns'])
                if release<=P['approval_delivery_ns'] or not 0<=release-t<=400_000_000:reason='source_release_age_or_approval'
                elif t+100_000_000>source['raw_imu_last_ns'] or release>raw[-1][1]:reason='terminal'
        if reason:why[reason]+=1;continue
        body=native/'native_trace'/f"body-{x['index']}.xyz"
        assert h.sha(body)==x['native_body_sha256'] and h.sha(native/'world_scans'/w['file'])==x['native_world_sha256']
        xyz=np.fromfile(body,dtype='<f4').reshape(-1,3);assert len(xyz)==x['points'] and np.isfinite(xyz).all()
        pkt=PointCloud2();stamp(pkt,t);pkt.header.frame_id='imu';pkt.height=1;pkt.width=len(xyz)
        pkt.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
        pkt.point_step=12;pkt.row_step=12*pkt.width;pkt.is_bigendian=False;pkt.is_dense=True;pkt.data=xyz.tobytes()
        v=serialize_message(pkt);assert bytes(deserialize_message(v,PointCloud2).data)==xyz.tobytes()
        roster.append(dict(source_ns=t,release_ns=release,lio_delivery_ns=liodelivery[t],scan_sha256=x['native_body_sha256'],
            xyz_sha256=sha(xyz.tobytes()),point_count=len(xyz),original_seq=x['original_seq'],tail_fraction=x['uncompensated_tail_points']/x['points']))
        data.append((SCAN,release,v));seen.add(t);last=t;why['selected']+=1
    assert len(roster)>10 and all(a['source_ns']<b['source_ns'] and a['release_ns']<=b['release_ns'] for a,b in zip(roster,roster[1:]))
    priority={IMU:0,LIO:1,ANCHOR:2,SCAN:3};data.sort(key=lambda x:(x[1],priority[x[0]]))
    assert [x for x in data if x[0] in (IMU,LIO)]==raw
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in SPECS.items():w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for n,d,b in data:w.write(n,b,d)
    del w
    assert list(p.rows(o/'bag'))==data
    Q=p.fingerprint(data);assert all(Q[k]==q[k] for k in q)
    h.write(o/'bag-input.json',Q);h.write(o/'roster.json',roster);h.write(o/'common-input.json',z['common'])
    h.write(o/'anchor-plan.json',P);h.write(o/'fixed-binding.json',B)
    for k in ('core.yaml','lio-roster.json','source-plan.json'):shutil.copyfile(shared/'H'/k,o/k)
    shutil.copyfile(shared/'shared-manifest.json',o/'shared-manifest.json')
    cfg=yaml.safe_load((shared/arm/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert a['enable_gnss'] is False and a['enable_map'] is True and a['joint_map_enu_mode']=='off'
    a['output_dir']=str((o/'run').resolve());(o/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in SPECS}))
    shutil.copyfile(map_path,o/'map.pcd');(o/'map.pcd').chmod(0o444)
    h.write(o/'prepare.json',dict(stage='Map-4K',dataset=ds,arm=arm,case=case,roster_count=len(roster),dispositions=dict(why),
        sensor_CDR_exact=True,source_cloud_hashes_exact=True,scan_frame='nominal_imu',map_observation_topic_in_bag=False,
        prior_anchor_only=True,archived_map_pose_input=False,query_truth_read=False,promotion=False))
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
    P=p.read(o/'anchor-plan.json');BOOT=P['source_bootstrap'];A=np.array(p.read(o/'fixed-binding.json')['T_map_lio']);assert h.sha(o/'map.pcd')==P['map_sha256'];m=GuardModels(o/'map.pcd');p.write(o/'model.json',m.stats())
    mode=p.read(o/'feedback-mode.json')['mode'];fb=Feedback(d,P['bootstrap_ns'],A,mode);sch=Schedule(p.read(o/'schedule-mode.json')['mode'],P['bootstrap_ns'])
    rclpy.init();node=Node('map4k_online_matcher');pool=ThreadPoolExecutor(max_workers=1)
    imu=[];lios=[];scans=[];anchors=[];decisions={};pending={};seeds={};future=None;active=None;last=None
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
        lios.append(t);L=pose(msg);fb.onlio(t,L,time.monotonic_ns())
        if t in want:seeds[t]=L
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
        began=time.monotonic_ns();out,stats=solve_guard(m,x,T);return out,stats,began,time.monotonic_ns()
    def tick():
        nonlocal future,active,last
        if future is not None and future.done():
            t,received,seed,L,prev,meta,policy=active;T,s,begin,end=future.result();now=time.monotonic_ns();age=max(imu[-1]-t,want[t]['release_ns']-t+now-received)
            kw=dict(**policy,geometry=s,source_scan_sha256=want[t]['scan_sha256'],seed_lio_ns=t,seed_T_map_imu=seed.tolist(),previous_published_source_ns=prev,feedback_seed=meta,
                received_monotonic_ns=received,work_begin_ns=begin,work_end_ns=end,decision_monotonic_ns=now,
                compute_ms=(end-begin)/1e6,callback_to_decision_ms=(now-received)/1e6,source_age_ms=age/1e6)
            if age<0 or age>400_000_000 or now-received>400_000_000:event(t,'deadline',**kw)
            elif T is None:event(t,'geometry_reject',**kw)
            else:
                msg=odom(t,T);pub.publish(msg);fb.publish(t,T,L,now);last=(t,T@np.linalg.inv(L));event(t,'published',T_map_imu=T.tolist(),position_m=T[:3,3].tolist(),**kw)
            future=None;active=None
        for t in sorted(list(pending)):
            x,received=pending[t]
            if (imu and imu[-1]-t>400_000_000) or want[t]['release_ns']-t+time.monotonic_ns()-received>400_000_000:
                event(t,'pending_deadline');del pending[t];continue
            if future is None and t in seeds and anchors==[P['bootstrap_ns']] and imu and imu[-1]>=t:
                L=seeds[t];prev=None if last is None else last[0];seed,meta=fb.select(t,L,time.monotonic_ns());assert prev is None or prev<t
                ack=meta['last_admitted_ns'];allowed,decision=sch.choose(t,ack)
                proof=None
                if ack is not None:
                    a,state,observed,line=next(z for z in reversed(fb.acks) if z[0]==ack)
                    assert state<=t and observed<=meta['seed_select_mono_ns']
                    proof=dict(process_ns=state,observed_mono_ns=observed,line_sha256=line)
                policy=dict(schedule=decision,schedule_ack=proof,schedule_select_mono_ns=meta['seed_select_mono_ns'])
                if not allowed:
                    event(t,'policy_skip',**policy);del pending[t];continue
                active=(t,received,seed,L,prev,meta,policy);future=pool.submit(work,x,seed);del pending[t];break
    def call(client,req):
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=8)
        assert f.done() and f.result() is not None
        return f.result()
    def endpoints():
        expected={IMU:('rosbag2_player',{'rtk_hf_estimator','map4k_online_matcher'}),LIO:('rosbag2_player',{'rtk_hf_estimator','map4k_online_matcher'}),
            ANCHOR:('rosbag2_player',{'rtk_hf_estimator','map4k_online_matcher'}),SCAN:('rosbag2_player',{'map4k_online_matcher'}),
            MAP:('map4k_online_matcher',{'rtk_hf_estimator'})}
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
                assert hf.poll() is None and time.monotonic()-start<900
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
    assert h.sha(o/'map.pcd')==P['map_sha256']

def audit(o):
    f=h.native();d=o/'run';q=p.read(o/'bag-input.json');cb=p.read(o/'producer-callbacks.json');P=p.read(o/'anchor-plan.json');BOOT=P['source_bootstrap']
    prep=p.read(o/'prepare.json');roster=p.read(o/'roster.json');expected=[x['source_ns'] for x in roster]
    assert cb['imu']==q[IMU]['header_ns'] and cb['lio']==q[LIO]['header_ns'] and cb['scan']==expected==q[SCAN]['header_ns'] and cb['anchor']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(x) for x in (d/'producer.jsonl').read_text().splitlines()]
    assert sorted(x['source_ns'] for x in rows)==expected and len(rows)==len(expected)
    sent=[x for x in rows if x['reason']=='published'];ts=[x['source_ns'] for x in sent];assert ts==sorted(set(ts))
    for x in sent:
        assert x['seed_lio_ns']==x['source_ns'] and 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400 and x['geometry']['reason']=='accepted'
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns'] and not (d/'gnss_received_ns.txt').exists()
    summary=p.read(d/'adapter_summary.json');lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum')
    assert len(lio)==summary['lio_received']==q[LIO]['count'] and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    assert summary['lio_pending_at_shutdown']==0 and all(summary.get(k,0)==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown')) and not summary['heading_locked']
    raw_span=(q[IMU]['header_ns'][-1]-q[IMU]['header_ns'][0])/1e9
    assert len(tr)>1000 and tr[-1,0]-tr[0,0]>raw_span-5
    raw_gap=np.diff(q[IMU]['header_ns']).max()/1e9
    assert np.max(np.diff(tr[:,0]))<=max(.2,raw_gap+.15)
    buf,mx=f.factor_audit(d,summary);assert not buf['GNSS_fixed'] and len(buf['LioAbsolute'])>0
    Q={k:q[k] for k in (IMU,LIO,ANCHOR)};P['clean_map_count']=len(sent)
    P['map_rows']=[dict(source_ns=x['source_ns'],record=dict(measurement=dict(position_m=x['position_m'])),T_map_imu=x['T_map_imu']) for x in sent]
    if sent:
        Q[MAP]=dict(header_ns=ts);p.write(o/'input.json',Q)
        A,accepted,events,stats=f.map_audit(o,summary,buf,dict(source_bootstrap=BOOT,map_rows=P['map_rows']),P)
    else:
        p.write(o/'input.json',Q)
        assert not buf['MapAbsolute'] and all(summary.get(k,0)==0 for k in ('map_seen','map_submitted','map_rejected','map_pending'))
        ar=f.s.csvrows(d/'map_prior_anchor.csv');assert [x['event'] for x in ar]==['capture','received','bound']
        assert all(int(x['source_ns'])==P['bootstrap_ns'] for x in ar)
        W,M,A=map(f.m.pose_row,ar);assert np.max(abs(M-np.array(BOOT['T_map_imu_at_bootstrap'])))<1e-8 and np.max(abs(A@W-M))<1e-8
        accepted=[];events={};stats={}
    p.write(o/'map-plan.json',P)
    def stat(k):
        v=[x[k] for x in rows if k in x];return dict(n=len(v),p50=float(np.median(v)),p95=float(np.percentile(v,95)),max=float(max(v))) if v else None
    af=[round(float(x['epoch'])*1e9) for x in accepted]
    report=dict(stage='Map-4K-live',integrity_pass=True,dataset=prep['dataset'],arm=prep['arm'],case=prep['case'],expected_scans=len(expected),
        producer_published=len(sent),producer_decisions=dict(C.Counter(x['reason'] for x in rows)),geometry_dispositions=dict(C.Counter(x['geometry']['reason'] for x in rows if 'geometry' in x)),
        map_factors=len(buf['MapAbsolute']),lio_factors=len(buf['LioAbsolute']),gnss_factors=0,map_events=events,map_stats=stats,graph_association_max_s=mx,
        compute_ms=stat('compute_ms'),callback_to_decision_ms=stat('callback_to_decision_ms'),source_age_ms=stat('source_age_ms'),
        anchor_T_map_hf_world=A.tolist(),hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),hf_max_output_gap_s=float(np.diff(tr[:,0]).max()),
        hf_max_position_step_m=float(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1).max()),last_graph_factor_ns=af[-1] if af else None,
        edge_inclusive_factor_outage_s=float(max(np.diff([P['bootstrap_ns'],*af,q[IMU]['header_ns'][-1]]))/1e9),
        source_age_limit_ms=400,coverage_screen_pass=len(accepted)>=.75*len(expected) and len(accepted)>=.9*len(sent),
        exact_callback_accounting=True,live_map_matcher=True,nominal_native_body_and_recorded_LIO=True,prequalified_bootstrap_anchor=True,
        causal_previous_producer_publication_only=False,hf_feedback=True,feedback_mode=p.read(o/'feedback-mode.json')['mode'],query_truth_read=False,covariance_qualified=False,formal_accuracy=False,promotion=False)
    from audit_feedback import audit as feedback_audit
    report['feedback_audit']=feedback_audit(o)
    report['schedule_audit']=schedule_audit(o,rows,P['bootstrap_ns'],af)
    p.write(o/'G-report.json',report);print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='prepare':prepare(a[0],a[1],*map(Path,a[2:]))
    else:{'replay':replay,'audit':audit}[mode](Path(a[0]))



