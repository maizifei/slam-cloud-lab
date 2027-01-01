"""One-times ROS2 replay: fresh map matcher consumes actual HF fused ENU callbacks.
No post-approval archived map observations are played or used for seeds.
The original bag is filtered to immutable IMU, LIO, fixed GNSS, and anchor.
Scan PCDs are from the locked native LIO export, fetched on actual LIO arrival.
"""
import collections,copy,concurrent.futures,hashlib,os,shutil,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
from joint_tapes import p,read,write,sha,I,L,G,A,M,contract
from dense_shadow import verify_tape,scan_rows,pcd,GuardModels,solve_guard,split,support,g,mat
sys.path.insert(0,str(H.parent/'map4wr1'))
from tapes import write_exact_bag
import canonical_cdr as cdr
NS=10**9
BASE=np.array([-.073,-.023,-.172])
TOPICS=(I,L,G,A,M)
def stamp(m):return int(m.header.stamp.sec)*NS+int(m.header.stamp.nanosec)
def pose(m):
    v=m.pose.pose.position;r=m.pose.pose.orientation
    return mat(np.array([v.x,v.y,v.z,r.x,r.y,r.z,r.w]))
def interp(history,t):
    # All brackets are already received when this function is called.
    ts=[x[0] for x in history]
    i=int(np.searchsorted(ts,t))
    if i<len(ts) and ts[i]==t:return history[i][1],(ts[i],ts[i])
    if i==0 or i==len(ts):return None
    a,X=history[i-1];b,Y=history[i]
    if b-a>250_000_000:return None
    u=(t-a)/(b-a);T=np.eye(4)
    T[:3,3]=(1-u)*X[:3,3]+u*Y[:3,3]
    T[:3,:3]=Slerp([0.,1.],Rotation.from_matrix(np.stack([X[:3,:3],Y[:3,:3]])))([u]).as_matrix()[0]
    return T,(a,b)
def hf_seed(history,states,t,T,now):
    # Pick latest already-received HF state no later than scan source time,
    # convert published base-center pose to IMU and propagate by received LIO.
    for h,received,base in reversed(states):
        if h>t or received>now:continue
        if t-h>500_000_000:break
        bracket=interp(history,h)
        if bracket is None:continue
        Lh,b=bracket;assert b[0]<=h<=b[1]<=t
        W=base.copy();W[:3,3]-=W[:3,:3]@BASE
        seed=W@np.linalg.inv(Lh)@T
        return seed,dict(hf_source_ns=h,hf_received_steady_ns=received,lio_bracket_ns=list(b),hf_source_age_ms=(t-h)/1e6,T_enu_base=base.tolist(),T_lio_imu_at_h=Lh.tolist(),T_lio_imu_at_scan=T.tolist(),T_seed=seed.tolist())
    return None
def match(model,path,seed,delay_ms):
    w=time.perf_counter_ns();cpu=time.process_time_ns()
    x=pcd(path);s=support(model.base,g.ds(x),seed);V,d=solve_guard(model,x,seed)
    check=split(model.model if d['route']=='MS-fallback' else model.base,x,seed) if V is not None else None
    wall=(time.perf_counter_ns()-w)/1e6;cpu_ms=(time.process_time_ns()-cpu)/1e6
    delay_start=time.monotonic_ns()
    if delay_ms:time.sleep(delay_ms/1000)
    return V,d,check,s,wall,cpu_ms,(time.monotonic_ns()-delay_start)/1e6
def run(policy,seed_mode,query,batch,tapes,timing,out,deadline_ms,delay_ms):
    import rclpy,rosbag2_py as rb
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix,Imu
    from rosbag2_interfaces.srv import Resume
    from rclpy.serialization import deserialize_message
    sys.path.insert(0,str(H.parent/'map1c3b3'))
    import full
    assert policy in ('dense','outage','hybrid20') and seed_mode in ('hf','match')
    assert deadline_ms in (200,250) and delay_ms in (0,40) and policy=='outage' and seed_mode=='hf'
    deadline_ns=deadline_ms*1_000_000;sensor_guard_ns=deadline_ns+50_000_000
    c=contract();src=tapes/'J050';old=read(src/'input.json');plan=read(src/'map-plan.json');source=read(src/'source.json')
    raw=list(p.rows(src/'bag'));assert p.fingerprint(raw)==old and p.compact(old)==read(tapes/'prepare-report.json')['bags']['J050']
    assert all(p.compact(old)[k]==c['shared_fingerprints'][k] for k in (I,L,G,A))
    assert plan['bootstrap_ns']==c['boot_ns'] and plan['approval_ns']==c['approval_ns'] and plan['source_bootstrap']['anchor_b1_report_sha256']==c['query_shadow_sha256']
    verify_tape(query,'stadtgarten_seq2');b=read(batch/'report.json');roster=read(timing/'report.json')
    assert sha(batch/'map.pcd')==b['map_sha256']==roster['map_sha256']==plan['map_sha256']==c['source_map_sha256']
    assert roster['query_manifest_sha256']==sha(query/'source-manifest.json') and b['survey_gate_only'] and not b['query_data_used']
    scans={t:f for f,t,v in scan_rows(query)};chosen=[int(r['source_ns']) for r in roster['rows'] if r['source_ns']>plan['approval_ns']]
    assert len(chosen)==191 and set(chosen)<=set(scans)
    candidate=set(chosen);lio_delivery={p.epoch(v):d for n,d,v in raw if n==L}
    assert sorted(lio_delivery)==old[L]['header_ns']
    max_imu=old[I]['header_ns'][-1];eligible={t for t in chosen if t in lio_delivery and t+sensor_guard_ns<=max_imu}
    model=GuardModels(batch/'map.pcd')
    out.mkdir(parents=True,exist_ok=True);o=out/'arm';o.mkdir();d=o/'run';d.mkdir()
    for k in ('common-input.json','plan.json','lio-roster.json','core.yaml','qos.yaml','adapter.yaml','georef.json'):shutil.copyfile(src/k,o/k)
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert a['joint_map_enu_mode']=='dataset_joint' and a['enable_map'] and a['enable_gnss'] and 'dataset_diag_gnss_sigma_scale' not in a
    assert np.array_equal(a['base'],BASE)
    a.update(dataset_diag_gnss_sigma_scale=4,output_dir=str(d.resolve()))
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    rclpy.init();node=Node('map4zc_online_matcher')
    def qos(n):return QoSProfile(depth=n,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    pub=node.create_publisher(Odometry,M,qos(100))
    history=collections.deque();states=collections.deque();received={I:[],L:[],G:[]};rows=[];map_rows=[];emitted=[];hf_feedback=[]
    seen=set();work=None;last_imu=None;last_fix=None;last_fix_src=None;recover=None;last_request=None;Aseed=None;last_seed=None;seed_available=None
    faults=[];pool=concurrent.futures.ThreadPoolExecutor(max_workers=1)
    boot=plan['bootstrap_ns'];approval=plan['approval_ns'];base_anchor=np.array(plan['source_bootstrap']['T_map_imu_at_bootstrap'])
    def on_imu(raw_msg):
        nonlocal last_imu
        t=p.epoch(raw_msg);received[I].append(t);last_imu=t
    def on_gnss(raw_msg):
        nonlocal last_fix,last_fix_src,recover
        now=time.monotonic_ns();t=p.epoch(raw_msg);received[G].append(t)
        if last_fix is not None and now-last_fix>=2*NS:recover=now
        last_fix=now;last_fix_src=t
    def on_hf(m):
        now=time.monotonic_ns();t=stamp(m)
        assert m.header.frame_id=='enu' and m.child_frame_id=='base_center'
        assert not states or t>states[-1][0],(t,states[-1][0] if states else None)
        T=pose(m);assert np.isfinite(T).all()
        states.append((t,now,T))
        while len(states)>2 and t-states[0][0]>3*NS:states.popleft()
    def complete():
        nonlocal work,Aseed,last_seed,seed_available
        if work is None or not work[0].done():return
        future,row,T=work;work=None
        V,detail,check,s,wall,cpu,actual_delay=future.result();now=time.monotonic_ns();t=row['source_ns']
        proxy_age=(now-row['arrival_steady_ns']+row['recorded_lio_delay_ns'])/1e6
        row.update(wall_ms=wall,cpu_ms=cpu,requested_delay_ms=delay_ms,measured_delay_ms=actual_delay,seed_support=s,guard=detail,split=check,guard_pass=bool(V is not None and check['passed']),source_to_ready_proxy_ms=proxy_age,ready_steady_ns=now,imu_epoch_at_ready_ns=last_imu)
        if not row['guard_pass']:row['decision']='guard_reject';return
        if proxy_age>deadline_ms or last_imu is None or last_imu-t>sensor_guard_ns:row['decision']='deadline_miss';return
        assert np.isfinite(V).all() and abs(np.linalg.det(V[:3,:3])-1)<1e-7
        q=Rotation.from_matrix(V[:3,:3]).as_quat().tolist();pos=V[:3,3].tolist()
        bytes_=cdr.encode(t,pos,q,cdr.COV)
        # Decode check before actual raw ROS publication, and keep exact bytes for audit.
        m=deserialize_message(bytes_,Odometry);assert stamp(m)==t and m.header.frame_id=='prior_map' and m.child_frame_id=='imu'
        before=time.monotonic_ns()
        if (before-row['arrival_steady_ns']+row['recorded_lio_delay_ns'])>deadline_ns:row['decision']='deadline_miss';return
        pub.publish(bytes_);published=time.monotonic_ns()
        # Sensor-clock witness, not measurement of physical DDS arrival at estimator.
        delivery=max(t,last_imu)
        row.update(decision='publish',publish_steady_ns=published,source_to_publish_proxy_ms=(published-row['arrival_steady_ns']+row['recorded_lio_delay_ns'])/1e6,delivery_ns=delivery,T_map_imu=V.tolist())
        if row['source_to_publish_proxy_ms']>deadline_ms:row['late_after_publish_call']=True
        map_rows.append(dict(source_ns=t,delivery_ns=delivery,T_map_imu=V.tolist(),record=dict(measurement=dict(position_m=pos,orientation_xyzw=q)),seed_from_accepted_ns=row.get('seed_from_accepted_ns')))
        emitted.append((M,delivery,bytes_));Aseed=V@np.linalg.inv(T);last_seed=t;seed_available=published
    def on_lio(m):
        nonlocal Aseed,last_seed,seed_available,last_request,work
        now=time.monotonic_ns();t=stamp(m);received[L].append(t)
        assert m.header.frame_id=='frontend_odom' and m.child_frame_id=='imu'
        T=pose(m);history.append((t,T))
        while len(history)>2 and t-history[0][0]>3*NS:history.popleft()
        if t==boot:
            Aseed=base_anchor@np.linalg.inv(T);last_seed=t;seed_available=now
        if t not in candidate:return
        assert t not in seen;seen.add(t)
        row=dict(source_ns=t,arrival_steady_ns=now,recorded_lio_delay_ns=int(lio_delivery[t]-t),imu_epoch_at_arrival_ns=last_imu,decision='unprocessed')
        rows.append(row)
        if t not in eligible:row['decision']='no_LIO_or_tail_support';return
        stale=last_fix is None or now-last_fix>=2*NS
        hold=recover is not None and now-recover<=5*NS
        periodic=last_request is None or now-last_request>=20*NS
        row.update(latest_fix_source_ns=last_fix_src,latest_fix_received_steady_ns=last_fix,recovery_start_steady_ns=recover,stale=stale,recovery_hold=hold,periodic_due=periodic)
        if not (policy=='dense' or stale or hold or (policy=='hybrid20' and periodic)):row['decision']='policy_skip';return
        if work is not None:row['decision']='busy_drop';return
        if last_seed is None:row['decision']='seed_unavailable';return
        if seed_mode=='hf':
            v=hf_seed(history,states,t,T,now)
            if v is None:row['decision']='hf_seed_unavailable';return
            seed,info=v;row.update(info,seed_kind='live_hf_propagated_by_received_lio')
            hf_feedback.append(dict(source_ns=t,**info,dispatch_steady_ns=now))
        else:
            assert last_seed<t and seed_available<=now
            seed=Aseed@T;row.update(seed_kind='last_published_map_or_anchor',seed_from_accepted_ns=last_seed,seed_available_steady_ns=seed_available)
        last_request=now;row['decision']='matching'
        work=(pool.submit(match,model,scans[t],seed,delay_ms),row,T)
    # Raw callbacks preserve source headers and observe actual DDS delivery.
    subs=[node.create_subscription(Imu,I,on_imu,qos(512),raw=True),node.create_subscription(NavSatFix,G,on_gnss,qos(100),raw=True),node.create_subscription(Odometry,L,on_lio,qos(100)),node.create_subscription(Odometry,'/rtk/fused_enu',on_hf,qos(100))]
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d.resolve()/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d.resolve()))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    hf=player=None;ex={};start=time.monotonic()
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
      try:
        hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(o/'core.yaml'),'--params-file',str(o/'adapter.yaml'),'-r','/imu_topic:='+I],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
        player=subprocess.Popen(['ros2','bag','play',str(src/'bag'),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(o/'qos.yaml'),'--topics',I,L,G,A],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
        client=node.create_client(Resume,'/rosbag2_player/resume');until=time.monotonic()+60
        while True:
            rclpy.spin_once(node,timeout_sec=.05)
            assert hf.poll() is None and player.poll() is None and time.monotonic()<until,'startup discovery timeout'
            detail={k:dict(pub=[x.node_name for x in node.get_publishers_info_by_topic(k)],sub=[x.node_name for x in node.get_subscriptions_info_by_topic(k)]) for k in TOPICS+('/rtk/fused_enu',)}
            if client.service_is_ready() and all(len(detail[k]['pub'])==1 and 'rtk_hf_estimator' in detail[k]['sub'] for k in (I,L,G,A,M)) and detail[M]['pub']==['map4zc_online_matcher'] and detail['/rtk/fused_enu']['pub']==['rtk_hf_estimator'] and all('map4zc_online_matcher' in detail[k]['sub'] for k in (I,L,G,'/rtk/fused_enu')):break
        assert all(not v for v in received.values()) and not states
        write(o/'startup_gate.json',dict(paused_before_data=True,detail=detail,no_archived_map_publisher=True))
        write(o/'endpoints.json',dict(absent=['/map/fixture_pose'],fixture_absent=True,anchor_only_map_absent=False,fused_enu_present=True,online_matcher_is_unique_map_publisher=True))
        resume=client.call_async(Resume.Request());rclpy.spin_until_future_complete(node,resume,timeout_sec=10);assert resume.done() and resume.result() is not None
        start=time.monotonic()
        while player.poll() is None:
            assert hf.poll() is None and time.monotonic()-start<1200
            complete();rclpy.spin_once(node,timeout_sec=.004)
        assert player.returncode==0 and hf.poll() is None
        ex.update(player_exit=0,estimator_alive=True,wall_s=time.monotonic()-start)
        until=time.monotonic()+6
        while time.monotonic()<until:
            complete();rclpy.spin_once(node,timeout_sec=.005)
        assert work is None
      finally:
        full.d1.stop(player);ex['estimator_exit']=full.d1.stop(hf);pool.shutdown(wait=True)
        node.destroy_node();rclpy.shutdown();write(o/'execution.json',ex)
        write(out/'online-trace.json',dict(policy=policy,seed_mode=seed_mode,deadline_ms=deadline_ms,delay_ms=delay_ms,sensor_guard_ms=sensor_guard_ns/1e6,rows=rows,hf_feedback=hf_feedback,map_rows=map_rows,execution=ex))
    assert ex['estimator_exit']==0 and ex['player_exit']==0
    assert all(received[k]==old[k]['header_ns'] for k in (I,L,G)),{k:(len(v),old[k]['count']) for k,v in received.items()}
    assert seen==candidate.intersection(lio_delivery) and len(rows)==len(seen)
    assert len(map_rows)>0 and (seed_mode!='hf' or len(hf_feedback)>0)
    # Build a post-run CDR witness from published bytes; never run it as input to HF.
    plan.update(clean_map_count=len(map_rows),map_rows=map_rows,dense_feedback_shadow_sha256=sha(out/'online-trace.json'),map_observations_inside_largest_fixed_gap=sum(plan['largest_fixed_gap_ns'][0]<x['source_ns']<plan['largest_fixed_gap_ns'][1] for x in map_rows),rematched_schedule=policy,live_feedback_seed_mode=seed_mode)
    actual=sorted([x for x in raw if x[0]!=M]+emitted,key=lambda x:(x[1],TOPICS.index(x[0])))
    q=p.fingerprint(actual);assert all(q[k]==old[k] for k in old if k!=M)
    cdr.verify_ros([x for x in raw if x[0]==A]+emitted,plan,out/'map-cdr-semantic.json')
    assert write_exact_bag(rb,o/'bag',TOPICS,actual)==actual
    source['map_rows']=map_rows;write(o/'source.json',source);write(o/'input.json',q);write(o/'map-plan.json',plan)
    write(o/'dense-source.json',dict(shadow_sha256=plan['dense_feedback_shadow_sha256'],map_fingerprint=p.compact(q)[M],map_count=len(map_rows),inside_longest_fixed_gap=plan['map_observations_inside_largest_fixed_gap'],source_map_sha256=c['source_map_sha256'],exact_prior_anchor=True,rematched_schedule=policy,formal_accuracy=False,promotion=False))
    counts=dict(collections.Counter(row['decision'] for row in rows))
    ages=[row['source_to_publish_proxy_ms'] for row in rows if row['decision']=='publish'];assert ages
    result=dict(stage='Map-4Z-D-live-ROS-deadline-stress',deadline_ms=deadline_ms,injected_delay_ms=delay_ms,sensor_guard_ms=sensor_guard_ns/1e6,eligible=len(eligible),measured_injected_delay_total_s=sum(row.get('measured_delay_ms',0) for row in rows)/1e3,delay_kind='worker sleep after solver, not CPU stress',policy=policy,seed_mode=seed_mode,opportunities=len(chosen),observed=len(rows),missing_no_lio=len(chosen)-len(rows),counts=counts,attempts=sum('wall_ms'in row for row in rows),published=len(map_rows),hf_feedback_attempts=len(hf_feedback),source_to_publish_proxy_p95_ms=float(np.percentile(ages,95)),source_to_publish_proxy_max_ms=float(max(ages)),matcher_wall_total_s=sum(row.get('wall_ms',0) for row in rows)/1e3,after_publish_deadline_exceeded=sum(row.get('late_after_publish_call',False) for row in rows),gnss_lio_imu_subscriber_epochs_exact=True,raw_nonmap_CDR_exact=True,archived_map_never_played=True,actual_live_ros=True,actual_HF_feedback=seed_mode=='hf',query_scan_delivery_proxy='PCD lookup triggered by actual LIO arrival; archive delivery offset + measured callback-to-publish wall',bag_witness_only=True,formal_accuracy=False,promotion=False)
    write(out/'live-report.json',result);print(result,flush=True)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:8]),*map(int,sys.argv[8:10]))
