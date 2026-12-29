"""S1 native scan-to-map + causal frozen S3 LIO TF prediction, same 1x B1-R1 sensor tape.
Only original pre-roll LIO, frozen map and a single seed are available; no reference.
"""
import csv,hashlib,json,math,os,signal,sqlite3,struct,subprocess,sys,time
from pathlib import Path
import numpy as np
import yaml
from controlled import head
from e06_tape import sha
from prepare import read
from e06_diag import diagnostic_level
from sensor_msgs.msg import PointCloud2,PointField,Imu
from geometry_msgs.msg import PoseWithCovarianceStamped,TransformStamped
from tf2_msgs.msg import TFMessage
from e06_b2c_causal import from_artifact
from e06_b2e2a_seed import maybe_seed
from e06_b2e2b_gap import Gap
from e06_b2e3a_mask import Mask,STAGE as MASK_STAGE
from e06_b2e3b_native import runtime_map,STAGE as MAP_STAGE
from e06_b2e4b_pacing import target_ns,RATES
from diagnostic_msgs.msg import DiagnosticArray
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from lifecycle_msgs.srv import ChangeState,GetState
from lifecycle_msgs.msg import Transition,State
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
import rclpy

def ns(st):return st.sec*1_000_000_000+st.nanosec
def stamp(st,t):st.sec=int(t//1_000_000_000);st.nanosec=int(t%1_000_000_000)
def cloud(data):
    t,h=head(data);tb,n,_,count=struct.unpack_from('<QIII',data,h)
    assert tb==t and n==count and n>0 and 20*n-1<=len(data)-h-20<=20*n+4
    raw=np.ndarray(n,dtype=np.dtype([('dt','<u4'),('xyz','<f4',(3,)),('reflectivity','u1'),('tag','u1'),('line','u1')]),buffer=data,offset=h+20,strides=(20,))
    fmt=np.dtype({'names':['xyz','intensity','offset_time','tag','line'],'formats':[('<f4',(3,)),'<f4','<u4','u1','u1'],'offsets':[0,12,16,20,21],'itemsize':24})
    dst=np.zeros(n,dtype=fmt);dst['xyz']=raw['xyz'];dst['intensity']=raw['reflectivity'];dst['offset_time']=raw['dt'];dst['tag']=raw['tag'];dst['line']=raw['line']
    assert np.array_equal(dst['xyz'].view('<u4'),raw['xyz'].copy().view('<u4')) and np.array_equal(dst['offset_time'],raw['dt']) and np.array_equal(dst['intensity'],raw['reflectivity']) and np.array_equal(dst['line'],raw['line']) and np.array_equal(dst['tag'],raw['tag'])
    m=PointCloud2();stamp(m.header.stamp,t);m.header.frame_id='livox_frame'
    m.height=1;m.width=n;m.is_bigendian=False;m.is_dense=bool(np.isfinite(raw['xyz']).all());m.point_step=24;m.row_step=n*24;m.data=dst.tobytes()
    m.fields=[PointField(name=x,offset=o,datatype=d,count=1) for x,o,d in [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('offset_time',16,6),('tag',20,2),('line',21,2)]]
    return m

def main(ds,method,runtime,install,lio,out):
    assert method in ('NDT_OMP','SMALL_GICP');out.mkdir(parents=True,exist_ok=True)
    rate=os.environ.get('E06_PACING_PROFILE','ONE');assert rate in RATES
    assert {p.name for p in runtime.iterdir()}=={'map.pcd','tape.sqlite','seed.json','manifest.json'}
    m=read(runtime/'manifest.json');seed=read(runtime/'seed.json')
    full=os.environ.get('E06_LONG_PROFILE')=='FULL_CATALOG'
    assert m['dataset']==seed['dataset']==ds
    if full:
        from e06_b2e5b_runtime import verify_runtime
        verify_runtime(ds,runtime)
        assert rate=='ONE' and not any(os.environ.get(k) for k in ('E06_SEED_PROFILE','E06_MAP_PROFILE','E06_SCAN_GAP_PROFILE','E06_SCAN_MASK_PROFILE'))
    else:assert m['diagnostic_only']
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:assert sha(runtime/f)==m[k]
    selected_map,map_variant=runtime_map(ds,runtime,out)
    def map_intact():return sha(runtime/'map.pcd')==m['map_sha256'] and (map_variant is None or sha(selected_map)==map_variant['selected_map_sha256'])
    seed,intervention=maybe_seed(seed,runtime/'seed.json',out)
    gap=Gap(ds,seed['stamp_ns'],out)
    mask=Mask(ds,seed['stamp_ns'],out)
    cloud_topic=m['s1_cloud_topic'];exe=install/'lidar_localization_ros2/lib/lidar_localization_ros2/lidar_localization_node'
    assert exe.is_file()
    params={'use_sim_time':True,'registration_method':method,'use_pcd_map':True,'map_path':str(selected_map.resolve()),'set_initial_pose':False,'global_frame_id':'map','base_frame_id':'livox_frame','publish_initial_map':False,'publish_tf':False,'enable_map_odom_tf':False,'use_odom':False,'use_odom_tf_prediction':False,'use_twist_prediction':False,'use_imu_preintegration':False,'use_imu':False,'use_gtsam_smoother':False,'predict_pose_from_previous_delta':True,'use_continuous_time_deskew':True,'continuous_time_deskew_mode':'imu_pose_history','continuous_time_cloud_stamp_reference':'start','point_timestamp_unit':'auto','imu_preintegration_use_base_frame_transform':False,'scan_period':.05 if ds=='D03' else .1,'voxel_leaf_size':.2,'ndt_resolution':1.,'gicp_max_correspondence_distance':2.,'ndt_num_threads':1,'cloud_queue_depth':10,'cloud_reliable_qos':True,'imu_queue_depth':2000,'enable_local_map_crop':False,'enable_local_reacquisition':False,'enable_stale_reset_replay':False,'enable_rejected_seed_update':False,'enable_timer_publishing':False,'publish_bridge_pose_when_lost':False,'enable_reinitialization_request_output':True,'enable_debug':False,'path_max_poses':2000,'reject_above_score_threshold':True,'score_threshold':2.0,'min_inlier_ratio':.45}
    params.update(publish_tf=True,enable_map_odom_tf=True,use_odom_tf_prediction=True,odom_frame_id='odom',level_map_to_odom=False,level_map_to_odom_tf_only=False)
    y=out/'params.yaml';y.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    receipt=dict(stage='E06-B2-C-S1-LIO-TF',dataset=ds,method=method,diagnostic_only=True,formal_accuracy=False,promotion=False,native_build_reused=True,external_odom=True,external_source_stage="E06-B1-R1-S3-LIO-only",external_pose_policy="T_world_imu * T_imu_lidar, scan-time bounded ZOH prediction (not source measurement); max 100ms; both source and arrival causal",imu_gyro_only=True,reference_runtime_access=False,manifest_sha256=sha(runtime/'manifest.json'),seed_sha256=m['seed_sha256'],map_sha256=m['map_sha256'],binary_sha256=sha(exe),seed_sent=0,seed_ack=False,seed_stamp_ns=seed["stamp_ns"],sent_clouds=0,sent_imu=0,complete=False)
    if 'E06_PACING_PROFILE' in os.environ:receipt.update(pacing_profile=rate,pacing_rate=list(RATES[rate]),pacing_basis='integer bag-arrival delta / wall rate; sensor timestamps unchanged')
    if intervention is not None:receipt.update(stage='E06-B2-E2-A-S1',seed_intervention=intervention)
    if map_variant is not None:receipt.update(stage=MAP_STAGE+'-S1',map_variant=map_variant)
    def save():(out/'receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    if full:receipt.update(stage='E06-B2-E5-D2-S1',external_source_stage='E06-B2-E5-D1',catalog_sha256=m['catalog_sha256'],causal_skip_policy='skip original cloud when no causal TF; keep all IMU and full denominator')
    save()
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        queries=list(db.execute('SELECT stamp_ns,bag_ns FROM packets WHERE topic=? AND stamp_ns>=? ORDER BY seq',(cloud_topic,seed['stamp_ns'])))
    if full:
        from e06_b2e5d2_causal import from_full
        plan,miss,src=from_full(ds,lio,Path(os.environ['E06_LIO_AUDIT']),m,queries)
    else:plan,miss,src=from_artifact(ds,lio,m,receipt['manifest_sha256'],queries)
    ages=[v['source_age_ns']/1e6 for v in plan.values()]
    receipt.update(odom_expected=len(queries),odom_available=len(plan),odom_missing=len(miss),odom_age_ms_p50_p95_p99_max=np.percentile(ages,[50,95,99,100]).tolist() if ages else None,lio_receipt_sha256=sha(lio/'receipt.json'),lio_pose_sha256=sha(lio/'imu-odom.jsonl'),tf_emitted=0,seed_anchor_tf=False)
    (out/'tf-plan.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in plan.values()))
    (out/'tf-missing.json').write_text(json.dumps(miss,indent=2)+'\n')
    save()
    # No missing post-seed TF allowed in this experiment; otherwise native tf2
    # could interpolate a later query prediction. Retain explicit failure evidence.
    assert (full or len(plan)==len(queries)) and seed['stamp_ns'] in plan,'causal input qualification failed'
    log=(out/'native.log').open('w')
    proc=subprocess.Popen([str(exe),'--ros-args','--params-file',str(y.resolve())],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init();node=rclpy.create_node('e06_driver')
    qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
    pub_cloud=node.create_publisher(PointCloud2,'/cloud',qos)
    pub_imu=node.create_publisher(Imu,'/imu',QoSProfile(depth=2000,reliability=ReliabilityPolicy.RELIABLE))
    pub_clk=node.create_publisher(Clock,'/clock',QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
    pub_seed=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    pub_tf=node.create_publisher(TFMessage,'/tf',QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE))
    anchors=[];tf_sent=[];causal_skipped=[]
    poses=[];statuses=[];requests=[];sent=[];samples=[];seed_wait=False;launch_t=time.monotonic_ns()
    def pose_cb(p):
        vv=[p.pose.pose.position.x,p.pose.pose.position.y,p.pose.pose.position.z,p.pose.pose.orientation.x,p.pose.pose.orientation.y,p.pose.pose.orientation.z,p.pose.pose.orientation.w]
        assert all(map(math.isfinite,vv))
        poses.append(dict(stamp_ns=ns(p.header.stamp),recv_mono_ns=time.monotonic_ns(),frame=p.header.frame_id,seed_ack_phase=seed_wait,pose=vv))
    def tf_cb(msg):
        for tr in msg.transforms:
            if tr.header.frame_id=='map' and tr.child_frame_id=='odom':
                anchors.append(dict(stamp_ns=ns(tr.header.stamp),recv_mono_ns=time.monotonic_ns()))
    node.create_subscription(TFMessage,'/tf',tf_cb,1000)
    def odom_tf(t):
        witness=plan[t];p=witness['pose'];tr=TransformStamped()
        stamp(tr.header.stamp,t);tr.header.frame_id='odom';tr.child_frame_id='livox_frame'
        tr.transform.translation.x,tr.transform.translation.y,tr.transform.translation.z=p[:3]
        tr.transform.rotation.x,tr.transform.rotation.y,tr.transform.rotation.z,tr.transform.rotation.w=p[3:]
        msg=TFMessage();msg.transforms=[tr];pub_tf.publish(msg);receipt['tf_emitted']+=1
        tf_sent.append(dict(query_ns=t,source_stamp_ns=witness['source_stamp_ns'],source_age_ns=witness['source_age_ns'],driver_sent_mono_ns=time.monotonic_ns()))
        pump(.005)
    def stat_cb(p):statuses.append(dict(stamp_ns=ns(p.header.stamp),recv_mono_ns=time.monotonic_ns(),status=[dict(name=s.name,level=diagnostic_level(s.level),message=s.message,values={x.key:x.value for x in s.values}) for s in p.status]))
    def req_cb(p):requests.append(dict(recv_mono_ns=time.monotonic_ns(),request=p.data))
    # Reliable volatile reader receives future native messages; don't receive stale pose from a prior process.
    node.create_subscription(PoseWithCovarianceStamped,'/pcl_pose',pose_cb,qos)
    node.create_subscription(DiagnosticArray,'/alignment_status',stat_cb,qos)
    node.create_subscription(Bool,'/reinitialization_requested',req_cb,qos)
    def pump(seconds=0.):
        until=time.monotonic()+seconds
        while True:
            if proc.poll() is not None:raise RuntimeError('native process exited: '+str(proc.returncode))
            rclpy.spin_once(node,timeout_sec=min(.005,max(0.,until-time.monotonic())))
            if time.monotonic()>=until:break
    def service(c,req,timeout=90):
        assert c.wait_for_service(timeout_sec=30)
        future=c.call_async(req);deadline=time.monotonic()+timeout
        while not future.done():
            pump(.01)
            if time.monotonic()>deadline:raise TimeoutError('lifecycle service')
        return future.result()
    def clk(t):
        c=Clock();stamp(c.clock,t);pub_clk.publish(c)
    def sample():
        try:
            p=Path('/proc')/str(proc.pid);lines=(p/'status').read_text().splitlines()
            st={l.split(':')[0]:l.split(':')[1].strip() for l in lines if ':' in l}
            ticks=(p/'stat').read_text().rsplit(')',1)[1].split()
            samples.append(dict(mono_ns=time.monotonic_ns(),rss_kib=int(st['VmRSS'].split()[0]),hwm_kib=int(st['VmHWM'].split()[0]),threads=int(st['Threads']),cpu_ticks=int(ticks[11])+int(ticks[12])))
        except (OSError,KeyError):pass
    try:
        with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            db.execute('PRAGMA trusted_schema=OFF')
            first=int(db.execute('SELECT MIN(bag_ns) FROM packets WHERE topic IN (?,?)',(cloud_topic,'/livox/imu')).fetchone()[0])
            ch=node.create_client(ChangeState,'/lidar_localization/change_state')
            gs=node.create_client(GetState,'/lidar_localization/get_state')
            for tid,want in [(Transition.TRANSITION_CONFIGURE,State.PRIMARY_STATE_INACTIVE),(Transition.TRANSITION_ACTIVATE,State.PRIMARY_STATE_ACTIVE)]:
                q=ChangeState.Request();q.transition.id=tid;assert service(ch,q).success
                assert service(gs,GetState.Request()).current_state.id==want
            deadline=time.monotonic()+15
            while not(pub_cloud.get_subscription_count() and pub_imu.get_subscription_count() and pub_seed.get_subscription_count() and pub_tf.get_subscription_count()>=2):
                pump(.05);assert time.monotonic()<deadline
            clk(first);pump(.2)
            t0=time.monotonic_ns();receipt['schedule_mono_ns']=t0;receipt['first_bag_ns']=first
            next_sample=t0
            for topic,ts,arrival,data in db.execute('SELECT topic,stamp_ns,bag_ns,data FROM packets WHERE topic IN (?,?) ORDER BY seq',(cloud_topic,'/livox/imu')):
                target=target_ns(t0,first,arrival,rate)
                while time.monotonic_ns()<target:pump(max(0.,min(.005,(target-time.monotonic_ns())/1e9)))
                clk(arrival);pump()
                skip=gap.observe(topic==cloud_topic,ts,arrival,data)
                if topic==cloud_topic and ts>=seed['stamp_ns']:
                    if full and ts not in plan:
                        causal_skipped.append([ts,arrival]);continue
                    odom_tf(ts)
                if topic==cloud_topic and ts==seed['stamp_ns']:
                    assert receipt['seed_sent']==0
                    s=PoseWithCovarianceStamped();stamp(s.header.stamp,ts);s.header.frame_id='map'
                    s.pose.pose.position.x,s.pose.pose.position.y,s.pose.pose.position.z=seed['pose_xyzw'][:3]
                    s.pose.pose.orientation.x,s.pose.pose.orientation.y,s.pose.pose.orientation.z,s.pose.pose.orientation.w=seed['pose_xyzw'][3:]
                    for i in (0,7,14):s.pose.covariance[i]=.05**2
                    for i in (21,28,35):s.pose.covariance[i]=math.radians(1)**2
                    seed_wait=True;ack_start=time.monotonic_ns();pub_seed.publish(s);receipt['seed_sent']=1
                    end=time.monotonic()+6
                    while not (any(x['seed_ack_phase'] and x['stamp_ns']==ts for x in poses) and any(x['stamp_ns']==ts for x in anchors)):
                        pump(.005)
                        if time.monotonic()>end:raise TimeoutError('initial pose ACK missing')
                    seed_wait=False;receipt['seed_ack']=True;receipt['seed_anchor_tf']=True;receipt['seed_ack_ms']=(time.monotonic_ns()-ack_start)/1e6
                if topic==cloud_topic:
                    if skip:pump();continue  # external LIO TF was still emitted
                    if ds=='D03':msg=cloud(data);assert ns(msg.header.stamp)==ts
                    else:
                        # Original serialized PointCloud2 is published verbatim.
                        if 'pc2_fields' not in receipt or mask.active:
                            msg=deserialize_message(data,PointCloud2);assert ns(msg.header.stamp)==ts and msg.header.frame_id=='livox_frame'
                            receipt['pc2_fields']=[dict(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in msg.fields]
                        if mask.active:
                            msg,changed=mask.process(msg,ts,arrival,data)
                            if not changed:msg=data
                        else:msg=data
                    tm=time.monotonic_ns();pub_cloud.publish(msg);sent.append([int(ts),int(arrival),tm,target,int(receipt['seed_ack'])])
                else:
                    mask.observe_imu(ts,arrival,data);pub_imu.publish(data);receipt['sent_imu']+=1
                if time.monotonic_ns()>=next_sample:sample();next_sample=time.monotonic_ns()+250_000_000
                pump()
            receipt['playback_wall_s']=(time.monotonic_ns()-t0)/1e9
            for _ in range(20):pump(.25);sample()
        native=[x for x in poses if not x['seed_ack_phase']]
        assert len(sent)+gap.dropped+len(causal_skipped)==m['counts'][cloud_topic] and receipt['sent_imu']==m['counts']['/livox/imu'] and receipt['seed_ack']
        receipt.update(sent_clouds=len(sent),native_poses=len(native),alignment_status_events=len(statuses),reinit_true_events=sum(x['request'] for x in requests),map_unchanged=map_intact(),rss_hwm_kib=max([x['hwm_kib'] for x in samples],default=0),cpu_ticks=0 if not samples else samples[-1]['cpu_ticks'],clock_ticks_per_sec=os.sysconf('SC_CLK_TCK'),complete=True)
        receipt['smoke_pass']=bool(native and statuses and receipt['map_unchanged'])
        assert receipt['tf_emitted']==receipt['odom_available'] and receipt['seed_anchor_tf']
        save()
        assert receipt['map_unchanged'],'map altered'
    except BaseException as exc:
        receipt['failure']=dict(type=type(exc).__name__,message=str(exc));raise
    finally:
        if gap.active:receipt.update(stage=gap.stage+'-S1',scan_gap=gap.finish())
        if mask.active:receipt.update(stage=MASK_STAGE+'-S1',scan_mask=mask.finish())
        receipt['sent_clouds']=len(sent);receipt['native_poses']=sum(not x['seed_ack_phase'] for x in poses);receipt['alignment_status_events']=len(statuses)
        if samples:
            receipt.update(rss_hwm_kib=max(x['hwm_kib'] for x in samples),cpu_ticks=samples[-1]['cpu_ticks'],clock_ticks_per_sec=os.sysconf('SC_CLK_TCK'))
        for name,rows in [('poses.jsonl',poses),('status.jsonl',statuses),('reinit.jsonl',requests),('resources.jsonl',samples),('map-odom-tf.jsonl',anchors),('tf-sent.jsonl',tf_sent)]:
            with (out/name).open('w') as f:
                for x in rows:f.write(json.dumps(x)+'\n')
        with (out/'cloud-sends.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','bag_ns','sent_mono_ns','target_mono_ns','seed_admitted']);w.writerows(sent)
        if full:
            with (out/'causal-skipped.csv').open('w') as f:
                w=csv.writer(f);w.writerow(['stamp_ns','bag_ns']);w.writerows(causal_skipped)
            receipt.update(causal_skipped=len(causal_skipped),evidence_hashes={name:sha(out/name) for name in ('cloud-sends.csv','causal-skipped.csv','poses.jsonl','status.jsonl','tf-plan.jsonl','tf-sent.jsonl','tf-missing.json')})
        from collections import Counter
        sources=Counter(z['values'].get('registration_seed_source','not_reported') for x in statuses for z in x['status'])
        receipt['registration_seed_sources']=dict(sources)
        receipt['native_odom_seed_attempts']=sources.get('odom_tf_prediction',0)
        receipt['map_odom_tf_count']=len(anchors)
        if map_variant is not None:receipt.update(stage=MAP_STAGE+'-S1',map_variant=map_variant)
        receipt['map_unchanged']=map_intact();save()
        node.destroy_node();rclpy.shutdown()
        if proc.poll() is None:
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        log.close()
    print(ds,method,receipt)
    assert receipt['complete'] and receipt['native_odom_seed_attempts']>0,'no native odom-TF registration seed observed; not qualified'
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))


