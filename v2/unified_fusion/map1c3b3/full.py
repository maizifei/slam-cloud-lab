"""C3-B3: all five actual HF arms from one complete source-locked tape.
LIO is an immutable source-trajectory control, not a second frontend run.
No reference trajectory or query truth enters preparation, replay, or comparison.
"""
import collections as C,csv,json,os,shutil,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
import full_plan as f
p=f.p;H=Path(__file__).resolve().parent
import smoke as s
m=s.m;b=s.b;d1=s.d1
IMU,LIO,GNSS,MAP,ANCHOR=f.IMU,f.LIO,f.GNSS,f.MAP,f.ANCHOR
BASE=np.array([-.073,-.023,-.172])
def prepare(root,shared,out,previous):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix
    from rclpy.serialization import serialize_message,deserialize_message
    prev=p.read(previous/'paired-report.json')
    assert p.sha(previous/'paired-report.json')=='4565cd596e2656e7920b97f7ed2848616a83a322b199d1ca22d1e9d55e5cf72d'
    assert prev['passed'] and prev['exact_sensor_CDR'] and prev['exact_clean_GNSS_CDR'] and not prev['promotion']
    assert all(x['passed'] and not x['formal_accuracy_admission'] for x in prev['reports'].values())
    out.mkdir(parents=True)
    fixed,boot=m.source_preflight(root,out/'m_source_verified.json')
    P,raw,gs,ms,boot2,eligible=f.compute(fixed,shared);assert P==p.read(H/'LOCAL_PLAN.json') and boot==boot2
    assert m.semantic_audit(fixed,shared/'bag')==p.read(shared/'shared_receipt.json')['semantic']
    geo=p.read(fixed/'georef.json');gnss_cov=[.04,0.,0.,0.,.04,0.,0.,0.,.09]
    def serialize(msg):
        v=serialize_message(msg);assert deserialize_message(v,type(msg))==msg;return v
    def odom(t,T,cov):
        z=Odometry();m.stamp(z,t);z.header.frame_id='prior_map';z.child_frame_id='imu'
        z.pose.pose.position.x,z.pose.pose.position.y,z.pose.pose.position.z=map(float,T[:3,3])
        q=Rotation.from_matrix(T[:3,:3]).as_quat();z.pose.pose.orientation.x,z.pose.pose.orientation.y,z.pose.pose.orientation.z,z.pose.pose.orientation.w=map(float,q)
        z.pose.covariance=cov;return serialize(z)
    def fix(x):
        z=NavSatFix();m.stamp(z,int(x['source_ns']));z.header.frame_id='gnss_antenna';z.status.status=0;z.status.service=0
        z.latitude,z.longitude,z.altitude=map(float,x['lat_lon_h']);z.position_covariance=gnss_cov;z.position_covariance_type=2
        return serialize(z)
    anchors=[(ANCHOR,P['approval_ns'],odom(P['bootstrap_ns'],np.array(boot['T_map_imu_at_bootstrap']),[0.]*36))]
    cov=[0.]*36
    for k in range(6):cov[7*k]=.25 if k<3 else .04
    grow=[(GNSS,int(x['delivery_ns']),fix(x)) for x in gs]
    maps=[]
    for x in ms:
        v=x['record']['measurement'];maps.append((MAP,int(x['delivery_ns']),odom(int(x['source_ns']),m.ms.pose(v['position_m']+v['orientation_xyzw']),cov)))
    # Construct and serialize all absolute measurements exactly once.
    all_rows=s.ordered(raw+anchors+grow+maps)
    bag_receipts={}
    for arm,topics in f.TOPICS.items():
        o=out/arm;o.mkdir();data=[x for x in all_rows if x[0] in topics];bag=o/'bag'
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(bag),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type=s.TYPES[n],serialization_format='cdr'))
        for n,t,v in data:w.write(n,v,t)
        del w
        actual=list(p.rows(bag));assert actual==data,(arm,'CDR content or delivery mismatch')
        q=p.fingerprint(actual)
        assert set(q)==set(topics) and all(p.compact(q)[k]==v for k,v in P['imu_lio_fingerprints'].items())
        for topic,seq in [(GNSS,gs),(MAP,ms)]:
            if topic in q:assert q[topic]['header_ns']==[int(x['source_ns']) for x in seq]
        if ANCHOR in q:assert q[ANCHOR]['header_ns']==[P['bootstrap_ns']]
        p.write(o/'input.json',q);p.write(o/'plan.json',P);p.write(o/'georef.json',geo)
        p.write(o/'source.json',dict(arm=arm,gnss_rows=gs if GNSS in q else [],map_rows=ms if MAP in q else [],
            source_bootstrap=boot if ANCHOR in q else None,eligible_gnss_ns=eligible if GNSS in q else [],raw_identity=True,
            provisional_covariance=True,query_truth_read=False,promotion=False))
        cfg=yaml.safe_load((shared/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        a.update(enable_gnss=GNSS in q,enable_map=MAP in q,map_recorded_prior_only=MAP in q,map_fixture_only=False,joint_map_enu_mode='off')
        if ANCHOR in q:a['map_b1_report_sha256']=boot['anchor_b1_report_sha256']
        if arm in ('G-anchor','J050'):
            a.update(joint_map_enu_mode='joint' if arm=='J050' else 'anchor_only',joint_georef_sha256=p.sha(fixed/'georef.json'),joint_gnss_tape_sha256=p.sha(fixed/'gnss.json'))
        a['output_dir']='REPLAY_OUTPUT_DIR';(o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(shared/'core.yaml',o/'core.yaml')
        (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in q}))
        bag_receipts[arm]=p.compact(q)
    for topic in (IMU,LIO,GNSS,MAP,ANCHOR):
        ids={x[topic]['sha256'] for x in bag_receipts.values() if topic in x};assert len(ids)==1
    p.write(out/'prepare-report.json',dict(plan=P,b2_passed=True,b2_report_sha256=p.sha(previous/'paired-report.json'),
        all_rows_exact=True,all_shared_topics_exact=True,bags=bag_receipts,query_truth_read=False,promotion=False))
def replay(o):
    import rclpy
    from rclpy.node import Node
    o=o.resolve();d=o/'run';d.mkdir();q=p.read(o/'input.json');bag=o/'bag';arm=p.read(o/'source.json')['arm']
    assert set(q)==set(f.TOPICS[arm]) and p.fingerprint(p.rows(bag))==q
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str(d)
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    d1.TOPICS=list(q);env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    rclpy.init();node=Node('map1c3b3_graph_probe');hf=player=None;ex={}
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(o/'core.yaml'),'--params-file',str(o/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(bag),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(o/'qos.yaml'),'--topics',*d1.TOPICS],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            b.start_gate(node,(hf,player),o/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum',d/'map_prior_received_ns.txt'])
            off=['/map/fixture_pose']+[k for k in (GNSS,MAP,ANCHOR) if k not in q]
            for k in off:assert not node.get_publishers_info_by_topic(k) and not node.get_subscriptions_info_by_topic(k)
            enabled=GNSS in q;assert len(node.get_publishers_info_by_topic('/rtk/fused_enu'))==int(enabled)
            p.write(o/'endpoints.json',dict(absent=off,fixture_absent=True,anchor_only_map_absent=MAP not in q,fused_enu_present=enabled))
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<740
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=0,estimator_alive=True,wall_s=time.monotonic()-start);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();p.write(o/'execution.json',ex)
    assert ex['estimator_exit']==0 and p.fingerprint(p.rows(bag))==q
def traj(path):
    a=np.loadtxt(path);assert a.ndim==2 and a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    assert np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1.))<1e-6
    return a
def factor_audit(d,summary):
    buf=C.defaultdict(list);mx=C.defaultdict(float);raw=C.Counter();buffer=C.Counter()
    def key(n,t,k,dt):return n,round(float(t)*1e6),round(float(k)*1e6),round(float(dt)*1e6)
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_E2BR_ASSOC,' in line:
            n,t,k,dt,g,ok=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','GNSS_fixed','MapAbsolute') and int(ok)==1 and float(g)==.025 and abs(float(dt))<=.0250001
            raw[key(n,t,k,dt)]+=1
        elif 'HF_DIAG_FACTOR,' in line:
            n,t,status,k,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','GNSS_fixed','MapAbsolute') and status=='buffered' and abs(float(dt))<=.0250001
            buf[n].append(round(float(t)*1e6));mx[n]=max(mx[n],abs(float(dt)));buffer[key(n,t,k,dt)]+=1
    # Core emits raw association for LIO and GNSS, and buffered association for all three;
    # MapAbsolute is explicitly checked against adapter submission/innovation traces.
    assert C.Counter({k:v for k,v in buffer.items() if k[0] != 'MapAbsolute'})==C.Counter({k:v for k,v in raw.items() if k[0]!='MapAbsolute'})
    if any(k[0]=='MapAbsolute' for k in raw):assert C.Counter({k:v for k,v in buffer.items() if k[0]=='MapAbsolute'})==C.Counter({k:v for k,v in raw.items() if k[0]=='MapAbsolute'})
    for n,k in [('LioAbsolute','lio_submitted'),('GNSS_fixed','gnss_submitted'),('MapAbsolute','map_submitted')]:
        assert len(buf[n])==len(set(buf[n]))==summary.get(k,0)
    return buf,dict(mx)
def epochs_match(actual,want):
    assert len(actual)==len(want) and all(abs(a-z)<=1 for a,z in zip(sorted(actual),sorted(want))), (len(actual),len(want))
def map_audit(o,summary,buf,src,P):
    d=o/'run';q=p.read(o/'input.json');A=None;accepted=[];counts=C.Counter();stats={}
    if ANCHOR in q:
        rows=s.csvrows(d/'map_prior_anchor.csv');assert [x['event'] for x in rows]==['capture','received','bound']
        assert all(int(x['source_ns'])==P['bootstrap_ns'] for x in rows)
        c,z,a=rows;W,M,A=map(m.pose_row,rows);T=np.array(src['source_bootstrap']['T_map_imu_at_bootstrap']);t=P['bootstrap_ns']*1e-9
        assert float(c['lo_s'])<=t<=float(c['hi_s']) and 0<float(c['hi_s'])-float(c['lo_s'])<=.075
        assert float(c['state_s'])<P['approval_ns']*1e-9 and abs(float(a['state_s'])-P['approval_ns']*1e-9)<=.075
        assert np.max(abs(M-T))<1e-8 and np.max(abs(A@W-M))<1e-8
        stats['anchor_bound_state_s']=float(a['state_s'])
    else:assert not (d/'map_prior_anchor.csv').exists()
    if MAP in q:
        assert s.nsrows(d/'map_prior_received_ns.txt')==q[MAP]['header_ns'] and summary['map_pending']==0
        rows=s.csvrows(d/'map_prior_decisions.csv');counts=C.Counter(x['event'] for x in rows);accepted=[x for x in rows if x['event']=='submit']
        assert len(rows)==summary['map_seen']==P['clean_map_count']==summary['map_submitted']+summary['map_rejected']
        assert np.all(abs(np.array([float(x['epoch']) for x in rows])-np.array(q[MAP]['header_ns'])*1e-9)<=1e-6)
        assert counts['nonmonotonic']==0 and len(accepted)==summary['map_submitted']
        epochs_match(buf['MapAbsolute'],[round(float(x['epoch'])*1e6) for x in accepted])
        for x in accepted:
            assert 0<=float(x['process_state'])-float(x['epoch'])<=.5 and abs(float(x['witness'])-float(x['epoch']))<=.0250001
            assert abs(float(x['sigma_rot'])-.2)<1e-12 and abs(float(x['sigma_pos'])-.5)<1e-12
        # Independently verify each submitted measurement's position in HF world.
        source={round(int(x['source_ns'])/1e3):x['record']['measurement']['position_m'] for x in src['map_rows']}
        assert len(source)==len(rows)
        for x in accepted:
            t=round(float(x['epoch'])*1e6);k=min((t-1,t,t+1),key=lambda n:0 if n in source else 1);assert k in source
            expected=A[:3,:3].T@(np.array(source[k])-A[:3,3]);got=np.array([float(x[a]) for a in ('zx','zy','zz')])
            assert np.max(abs(expected-got))<1e-7
        innov=s.csvrows(d/'map_prior_innovation.csv')
        assert len(innov)==counts['submit']+counts['innovation'] and sum(int(x['pass']) for x in innov)==counts['submit']
        assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in innov)
        stats.update(position_m=m.stats([float(x['position_m']) for x in innov]),rotation_rad=m.stats([float(x['rotation_rad']) for x in innov]))
    else:assert 'map_seen' not in summary and not (d/'map_prior_received_ns.txt').exists() and len(buf['MapAbsolute'])==0
    return A,accepted,dict(counts),stats
def ecef_rot(lla):
    lat,lon,h=lla;lat,lon=np.deg2rad([lat,lon]);u=np.sin(lat);v=np.cos(lat);a=np.sin(lon);c=np.cos(lon);e2=6.6943799901413165e-3
    n=6378137./np.sqrt(1-e2*u*u)
    return np.array([(n+h)*v*c,(n+h)*v*a,(n*(1-e2)+h)*u]),np.array([[-a,c,0],[-u*c,-u*a,v],[v*c,v*a,u]])
def enu_change(origin,target):
    x,r=ecef_rot(origin);y,t=ecef_rot(target);T=np.eye(4);T[:3,:3]=t@r.T;T[:3,3]=t@(x-y);return T
def transformed(tr,T,base=True):
    r=Rotation.from_quat(tr[:,4:]);z=tr[:,1:4]+(r.apply(BASE) if base else 0)
    return np.column_stack([tr[:,0],z@T[:3,:3].T+T[:3,3],(Rotation.from_matrix(T[:3,:3])*r).as_quat()])
def verify_global(tr,glob,T):
    ix=np.searchsorted(tr[:,0],glob[:,0])
    assert np.all(ix<len(tr)) and np.array_equal(tr[ix,0],glob[:,0])
    g=transformed(tr[ix],T)
    assert np.max(abs(g[:,1:4]-glob[:,1:4]))<2e-7
    err=(Rotation.from_quat(g[:,4:]).inv()*Rotation.from_quat(glob[:,4:])).magnitude()
    assert err.max()<1e-7
def audit(o):
    d=o/'run';q=p.read(o/'input.json');P=p.read(o/'plan.json');src=p.read(o/'source.json');arm=src['arm'];summary=p.read(d/'adapter_summary.json');geo=p.read(o/'georef.json')
    assert P==p.read(H/'LOCAL_PLAN.json') and set(q)==set(f.TOPICS[arm])
    assert s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns']
    tr=traj(d/'hf_local.tum');lio=traj(d/'lio_local.tum')
    assert len(tr)>11000 and tr[-1,0]-tr[0,0]>P['full_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    assert len(lio)==summary['lio_received']==5867 and np.all(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9)<=1e-6)
    assert summary['lio_pending_at_shutdown']==0 and summary['lio_submitted']==5864
    buf,mx=factor_audit(d,summary)
    A,accepted,map_events,map_stats=map_audit(o,summary,buf,src,P)
    gst=[];gstats={};fixedT=None;nativeT=None;native_origin=None;global_start=None;enable=GNSS in q
    gap=P['largest_fixed_gap'];a,b_=gap['previous_source_ns']/1e9,gap['source_ns']/1e9
    gapmaps=sum(a<float(x['epoch'])<b_ for x in accepted)
    if MAP in q:
        # Previous M050 used exactly 547/547; enforce frozen map-only regression.
        assert (len(accepted)==547 and gapmaps==437) if arm=='M050' else (len(accepted)>=.9*547 and gapmaps>=.9*437)
    if enable:
        assert s.nsrows(d/'gnss_received_ns.txt')==q[GNSS]['header_ns'] and summary['gnss_seen']==1124 and summary['gnss_waiting']==len(P['recovery_wait_ns'])
        glob=traj(d/'traj_online.txt');assert len(glob)==summary['global_samples']>0
        global_start=float(glob[0,0]);native_origin=p.read(d/'enu_origin.json')
        assert glob[-1,0]>=tr[-1,0]-.2
        if arm in ('G-anchor','J050'):
            # Reuse all B2 joint mechanism assertions (source epochs, covariance,
            # queue lifecycle, actual buffered factors, terminal attribution).
            s.audit(o);jr=p.read(o/'report.json');(o/'report.json').rename(o/'joint_b2_contract.json')
            life=s.csvrows(d/'joint_gnss_lifecycle.csv');waiting=[int(x['source_ns']) for x in life if x['event']=='recovery_wait']
            assert waiting==P['recovery_wait_ns'] and summary['gnss_admitted']==P['expected_admitted_count']
            assert summary['joint_input_rejected']==0 and summary['joint_terminal_rejected']==1 and summary['joint_pending_at_shutdown']==0
            gst=[int(x['source_ns']) for x in life if x['event']=='submit']
            assert len(gst)>=.98*P['eligible_after_real_tail_count']
            assert set(gst).issubset(set(src['eligible_gnss_ns'][:-1])) and int(P['terminal_fix_ns']) not in gst
            fixedT=np.array(jr['T_enu_world']);assert native_origin==geo['origin_lat_lon_ellipsoid_h']
            assert not (d/'heading_alignment.txt').exists()
            gstats=dict(events=jr['events'],innovation_m=jr['gnss_innovation_m'],lifecycle_exact=True,
                recovery_wait_ns=waiting,terminal_attribution='actual lifecycle receipt')
            nativeT=fixedT
        else:
            # Native heading is intentionally unmodified: no joint anchor or
            # pre-lock per-fix lifecycle. Exact post-lock receipts + aggregate
            # pre-lock/terminal conservation (tail identity from source timing).
            assert arm=='G-native' and summary['heading_locked'] and not (d/'joint_enu_world.txt').exists()
            assert summary['gnss_rejected']==summary['gnss_nonmonotonic']==summary['gnss_queue_drop']==0
            assert summary['gnss_admitted']==P['expected_admitted_count'] and summary['gnss_pending_at_shutdown']==1
            assert summary['gnss_matched']==summary['gnss_admitted']-summary['gnss_pending_at_shutdown']
            lines=(d/'heading_alignment.txt').read_text().splitlines();lock,yaw,rmse,span=map(float,lines[0].split())
            nativeT=np.array([list(map(float,z.split())) for z in lines[1:]])
            assert nativeT.shape==(4,4) and np.isfinite(nativeT).all() and np.max(abs(nativeT[:3,:3]-Rotation.from_euler('z',yaw).as_matrix()))<1e-10
            events=s.csvrows(d/'events.csv');locks=[x for x in events if x['event']=='heading_locked'];assert len(locks)==1 and abs(float(locks[0]['timestamp'])-lock)<1e-5
            assert rmse<=.2 and span>=5 and lock<a
            rows=s.csvrows(d/'c1_gnss_pairs.csv');assert len(rows)==summary['gnss_submitted'] and all(int(x['submitted'])==1 and x['reason']=='raw' for x in rows)
            gst=[round(float(x['timestamp'])*1e6)*1000 for x in rows]
            want=[z for z in src['eligible_gnss_ns'][:-1] if z/1e9>lock+1e-6]
            epochs_match([round(z/1e3) for z in gst],[round(z/1e3) for z in want])
            epochs_match(buf['GNSS_fixed'],[round(z/1e3) for z in gst])
            pre=summary['gnss_matched']-summary['gnss_submitted'];assert pre==len(src['eligible_gnss_ns'])-1-len(want)
            rawsig=np.array([[float(x[k]) for k in ('sx','sy','sz')] for x in rows]);assert np.max(abs(rawsig-np.array([.2,.2,.3])))<1e-9
            assert np.max(abs(np.array(native_origin)-np.array(src['gnss_rows'][0]['lat_lon_h'])))<1e-10
            fixedT=enu_change(native_origin,geo['origin_lat_lon_ellipsoid_h'])@nativeT
            gstats=dict(heading_lock_source_s=lock,heading_yaw_rad=yaw,heading_fit_rmse_m=rmse,heading_span_m=span,
                prelock_matched_count=pre,terminal_pending_count=1,terminal_attribution='native count + source tail; no individual native terminal trace',
                lifecycle_exact=False,postlock_epoch_receipts_exact=True,aggregate_native_accounting=True)
        verify_global(tr,glob,nativeT)
        # The post-gap first eligible epoch must be used; no factor during the gap.
        assert not any(a+1e-6<z/1e9<b_-1e-6 for z in gst)
        recovered=[z for z in gst if z/1e9>=b_-1e-6];assert recovered and abs(recovered[0]-(gap['source_ns']+200_000_000))<=1000
        gstats.update(first_postgap_factor_ns=recovered[0],postgap_factors=len(recovered),global_samples=len(glob),first_global_state_s=global_start)
        np.savetxt(o/'fixed_enu_base.tum',transformed(tr[np.searchsorted(tr[:,0],glob[:,0])],fixedT),fmt='%.9f')
    else:
        assert all(summary[k]==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown'))
        assert not summary['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
        if A is not None:
            fixedT=np.array(geo['T_enu_map'])@A
            cut=tr[tr[:,0]>=map_stats['anchor_bound_state_s']]
            np.savetxt(o/'fixed_enu_base.tum',transformed(cut,fixedT),fmt='%.9f')
    steps=np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1);tm=tr[1:,0]
    rec=steps[(tm>=b_)&(tm<=b_+5.)];assert len(rec)>80
    if arm=='H':
        # Immutable pure-LIO control: original serialized numeric LIO poses,
        # from the exact receipt path; no map or GNSS and no alignment.
        shutil.copyfile(d/'lio_local.tum',o/'LIO_source.tum')
    report=dict(stage='Map-1-C3-B3',arm=arm,passed=True,summary=summary,fingerprints=p.compact(q),factor_receipts={k:len(v) for k,v in buf.items()},
        graph_association_max_s=mx,map_events=map_events,map_innovation=map_stats,map_factors_inside_largest_fixed_gap=gapmaps,gnss=gstats,
        T_map_world=A.tolist() if A is not None else None,T_fixed_enu_world=fixedT.tolist() if fixedT is not None else None,
        native_enu_origin=native_origin,native_T_enu_world=nativeT.tolist() if nativeT is not None else None,
        fixed_output_kind='actual_global_epochs_transformed_to_fixed_enu' if enable else ('offline_map_binding_after_approval' if A is not None else None),
        hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),max_sample_interval_s=float(np.max(np.diff(tr[:,0]))),
        local_step_m=m.stats(steps),postgap_first_5s_step_m=m.stats(rec),
        no_query_truth=True,live_frontend=False,covariance_qualified=False,formal_accuracy_admission=False,promotion=False)
    p.write(o/'report.json',report);print(json.dumps(report,indent=2))
def compare(root,out):
    reports={k:p.read(root/k/'arm/report.json') for k in f.ARMS};assert all(x['passed'] for x in reports.values())
    P=p.read(H/'LOCAL_PLAN.json')
    for topic in (IMU,LIO,GNSS,MAP,ANCHOR):
        assert len({x['fingerprints'][topic]['sha256'] for x in reports.values() if topic in x['fingerprints']})==1
    paths={k:root/k/'arm' for k in f.ARMS};tr={k:traj(paths[k]/'run/hf_local.tum') for k in f.ARMS}
    common={k:traj(paths[k]/'fixed_enu_base.tum') for k in f.ARMS if k!='H'}
    assert len(traj(paths['H']/'LIO_source.tum'))==5867
    a=P['largest_fixed_gap']['previous_source_ns']/1e9;b_=P['largest_fixed_gap']['source_ns']/1e9
    def diff(x,y):
        x,y=x[(x[:,0]>=y[0,0])&(x[:,0]<=y[-1,0])],y
        t=x[:,0];v=x[:,1:4]-np.column_stack([np.interp(t,y[:,0],y[:,i]) for i in (1,2,3)])
        def stat(mask):
            vv=v[mask];return dict(xyz_m=m.stats(np.linalg.norm(vv,axis=1)),horizontal_m=m.stats(np.linalg.norm(vv[:,:2],axis=1)),vertical_abs_m=m.stats(abs(vv[:,2]))) if len(vv) else None
        return dict(whole=stat(np.ones(len(t),bool)),pre_gap=stat(t<=a),gnss_fixed_gap=stat((t>a)&(t<b_)),
            first_5s_after_gap=stat((t>=b_)&(t<b_+5)),post_gap=stat(t>=b_))
    # Exact same world initial state for all map-bound arms; no query fit.
    binding={k:np.array(reports[k]['T_map_world']) for k in ('M050','G-anchor','J050')}
    bind_delta={k:float(np.max(abs(v-binding['J050']))) for k,v in binding.items()}
    assert max(bind_delta.values())<1e-5
    pair=[('J050','G-anchor'),('J050','M050'),('J050','G-native'),('G-anchor','G-native'),('M050','G-anchor')]
    fixed={a+'__vs__'+b:diff(common[a],common[b]) for a,b in pair}
    local={k+'__vs__H':diff(tr[k],tr['H']) for k in f.ARMS if k!='H'}
    out.parent.mkdir(parents=True,exist_ok=True)
    p.write(out,dict(stage='Map-1-C3-B3',passed=True,plan=P,reports=reports,all_same_topic_CDR_exact=True,
        pure_LIO_control=dict(samples=5867,raw_source_only=True,trajectory_frame='lio_world',no_per_arm_truth_fit=True),
        max_map_binding_difference=bind_delta,fixed_enu_base_pairwise_difference=fixed,
        raw_hf_world_pairwise_difference=local,comparison_not_accuracy=True,no_trajectory_alignment=True,
        query_truth_read=False,formal_accuracy_admission=False,promotion=False))
    print(out.read_text())
if __name__=='__main__':
    mode=sys.argv[1];{'prepare':prepare,'replay':replay,'audit':audit,'compare':compare}[mode](*map(Path,sys.argv[2:]))
