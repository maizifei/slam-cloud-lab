"""Frozen-HF map-only diagnostic with exact native IMU, locked LIO and accepted
past-match observations. No GNSS or truth is introduced into HF. For MAG4D
the original upstream reference-assisted seed remains explicitly diagnostic.
"""
import bisect,collections,hashlib,json,os,shutil,sqlite3,struct,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5p'))
import fpv2_hf_control as control
hc=control.hc;p=control.p;full=control.f
sys.path.insert(0,str(U/'map4wr1'))
import canonical_cdr as cdr
I,L,G,A,M=p.IMU,p.LIO,p.GNSS,p.ANCHOR,p.MAP
IMU,LIO,GNSS,ANCHOR,MAP=I,L,G,A,M
f,d1,b=full.f,full.d1,full.b
def lock(name,root,where=H/'INPUT_LOCK.json'):
    x=p.read(where)[name];hc.receipt.meta(x);hc.receipt.tree(x,root)
def read(path):return p.read(path)
def write(path,x):p.write(path,x)
def nearest(t,ts,tol=5):
    i=bisect.bisect_left(ts,t);a=min(ts[max(0,i-1):min(len(ts),i+1)],key=lambda x:abs(x-t))
    assert abs(a-t)<=tol,(a,t)
    return a
def relabel_odom(raw):
    # Preserve every floating field except a bounded quaternion unit normalization
    # (native Super-LIO has norm error up to 0.00164).
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    msg=deserialize_message(raw,Odometry);assert msg.header.frame_id=='world' and msg.child_frame_id==''
    assert len(raw)==716 and raw[16:22]==b'world\0'
    payload=bytearray(raw[4:12])
    def add(s):
        payload.extend(bytes((-len(payload))%4));v=s.encode()+b'\0';payload.extend(struct.pack('<I',len(v))+v)
    add('lio_world');add('imu');payload.extend(bytes((-len(payload))%8))
    v=list(struct.unpack_from('<4d',raw,36+24));norm=float(np.linalg.norm(v));assert abs(norm-1)<.002
    unit=[float(x/norm) for x in v];off=36+24
    out=raw[:4]+bytes(payload)+raw[36:off]+struct.pack('<4d',*unit)+raw[off+32:]
    msg.header.frame_id='lio_world';msg.child_frame_id='imu'
    msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=unit
    assert deserialize_message(out,Odometry)==msg and p.epoch(out)==p.epoch(raw)
    return out
def mag_raw(scene,native,base):
    lock('map5IR3-MAG4D-'+scene+'-native-tape',native,U/'map5p/INPUT_LOCK.json')
    native=native/'native';q=read(native/'report.json');assert q['stage']=='completed' and q['delivery_ordered_exact'] and not q['GNSS_fused']
    db=native/'measurements.sqlite3';assert hc.sha(db)==q['measurement_cdr_tape_sha256']
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as d:
        source=list(d.execute("SELECT topic,record_ns,header_ns,cdr FROM measurements WHERE topic IN ('/livox/imu','/lio/odom') ORDER BY record_ns,id"))
    ims=[(t,r) for n,r,t,z in source if n==I];end=ims[-1]
    assert all(a[0]<b[0] and a[1]<=b[1] for a,b in zip(ims,ims[1:]))
    raw=[];orig_lio=[];excluded=0
    for n,r,t,z in source:
        assert p.epoch(z)==t
        if n==L:
            if t+80_000_000>end[0] or r>end[1]:excluded+=1;continue
            orig_lio.append((n,r,z));z=relabel_odom(z)
        raw.append((n,r,z))
    cfg=yaml.safe_load((base/'arm/adapter.yaml').read_text());core=yaml.safe_load((base/'arm/core.yaml').read_text())
    core['/rtk_hf_estimator']['ros__parameters']['sensor_params']['imuRate']=200.0
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];assert not a['enable_gnss'] and not a['enable_map']
    a.update(output_dir='REPLAY_OUTPUT_DIR')
    return raw,cfg,core,dict(native_imu_CDR_exact=p.fingerprint(raw)[I]==p.fingerprint((n,r,z) for n,r,t,z in source if n==I)[I],LIO_frame_alias_and_bounded_quaternion_unit_normalization=True,LIO_quaternion_norm_error_bound=.002,raw_LIO_fingerprint=p.compact(p.fingerprint(orig_lio)),terminal_excluded=excluded,IMU_rate_hz=200,physical_frame_certified=False,reference_assisted_upstream=True)
def fp_raw(c1,base):
    # Existing exact lock and actual H results are mandatory.
    ll=read(U/'map5h/LIO_LOCK.json');hc.receipt.meta(ll);hc.receipt.tree(ll,c1)
    q=read(base/'arm/input.json');raw=list(p.rows(c1/'f2a2-bag'));end=q[I]['header_ns'][-1]
    raw=sorted([(I if n==control.RAW else n,r,z) for n,r,z in raw if n==control.RAW or (n==L and p.epoch(z)+80_000_000<=end)],key=lambda x:x[1])
    assert p.fingerprint(raw)==q
    return raw,yaml.safe_load((base/'arm/adapter.yaml').read_text()),yaml.safe_load((base/'arm/core.yaml').read_text()),dict(native_imu_CDR_exact=True,LIO_CDR_exact_to_Map5R_H=True,IMU_topic_alias_only=True,reference_assisted_upstream=False,physical_frame_certified=False)
def schedule(rows,ticks,lio,mag):
    ht=[x[0] for x in ticks];bt=[x[1] for x in ticks];ts=sorted(lio);accepted=[];reasons=collections.Counter()
    for x in rows:
        z=x.get('feedback',{});a=x['association']
        if not z.get('accepted') or not z.get('independent_split',{}).get('passed') or (not mag and not x.get('eligible_new')):
            reasons['not_eligible_or_geometry_rejected']+=1;continue
        assert a['extrapolated_points']==0
        t=a['state_ns']
        if t>ts[-1]+5 or t<ts[0]-5:reasons['outside_retained_lio']+=1;continue
        t=nearest(t,ts,0 if mag else 5)
        dep=nearest(a['available_after_lio_state_ns'],ts,0 if mag else 5) if a['available_after_lio_state_ns']<=ts[-1]+5 else None
        if dep is None:reasons['terminal_dependency_unavailable']+=1;continue
        ready=max(a['ready_record_ns' if mag else 'ready_proxy_ns'],lio[dep],lio[t])
        accepted.append(dict(source_ns=t,release_proxy_ns=ready,T=z['T_output_map_imu'],index=x['index'],dependency_ns=dep,split=z['independent_split']['disagreement']))
    boot=None;witness=[];approval=None
    for x in accepted:
        t=x['source_ns'];prior=[w for w in witness if w['release_proxy_ns']<t]
        if len(prior)>=3:
            # Actual IMU tick after capture and data dependency; no simulated IMU.
            ix=max(bisect.bisect_left(ht,t+350_000_000),bisect.bisect_left(bt,x['release_proxy_ns']))
            if ix<len(ht) and ht[ix]-t<=450_000_000 and bt[ix]-t<=480_000_000:
                boot=x;approval=ticks[ix];witness=prior[:3];break
        witness.append(x)
    assert boot is not None and len(witness)==3
    selected=[]
    for x in accepted:
        t=x['source_ns']
        if t<=approval[0]:reasons['reserved_for_bootstrap_or_preapproval']+=1;continue
        ix=bisect.bisect_left(bt,x['release_proxy_ns'])
        if ix>=len(bt) or ht[ix]<t or ht[ix]-t>400_000_000 or bt[ix]-t>430_000_000 or bt[ix]<=approval[1]:
            reasons['no_real_tick_within_delay_budget']+=1;continue
        selected.append(dict(x,delivery_ns=bt[ix]));reasons['scheduled']+=1
    assert selected and all(x['source_ns']<y['source_ns'] and x['delivery_ns']<y['delivery_ns'] for x,y in zip(selected,selected[1:]))
    return boot,approval,witness,selected,dict(reasons)
def prep(dataset,scene,arm,source,match,base,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    mag=dataset=='MAG4D';out.mkdir(parents=True,exist_ok=True)
    lock('map5R-FPV2-H-HF-control',base)
    raw,cfg,core,info=mag_raw(scene,source,base) if mag else fp_raw(source,base)
    q=p.fingerprint(raw);assert set(q)=={I,L};assert info['native_imu_CDR_exact']
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter'];a.update(enable_gnss=False,enable_map=arm=='M',map_fixture_only=False,map_recorded_prior_only=arm=='M',joint_map_enu_mode='off',output_dir='REPLAY_OUTPUT_DIR')
    maps=[];mr=[];br=None;plan=dict(dataset=dataset,scene=scene,arm=arm,formal_accuracy=False,promotion=False)
    if arm=='M':
        name=('map5P-MAG4D-' if mag else 'map5Q-FPV2-')+scene+'-motion-match';lock(name,match)
        r=read(match/'report.json');assert r['stage']=='completed' and not r['promotion']
        rows=read(match/('rows.json' if mag else 'max_end-rows.json'))
        ticks=[(p.epoch(z),t) for n,t,z in raw if n==I];lio={p.epoch(z):t for n,t,z in raw if n==L}
        boot,(approval,delivery),witness,selected,reasons=schedule(rows,ticks,lio,mag)
        ts=boot['source_ns'];ids=[f"split:{x['source_ns']}" for x in witness]
        mapsha=r['source_map_sha256'] if mag else {'campus':'62cc84b17c0b3847f051315a700ae2f880b9fa5cdbfe80ab9c5744dab4772dd2','north':'b1fe784172ef16efe192fdd19ca9801473ba953df9c48c8362820ed7b60ffcdc'}[scene]
        a.update(map_anchor_mode='dataset_diagnostic',map_anchor_boot_ns=ts,map_anchor_approval_ns=approval,map_anchor_asset_sha256=mapsha,map_anchor_seed_id=f"past-match-diagnostic:{ts}",map_anchor_validation_ids=ids,map_b1_report_sha256=hc.sha(match/'report.json'))
        def encode(x,cov):
            T=np.array(x['T']);pos=T[:3,3].tolist();ori=Rotation.from_matrix(T[:3,:3]).as_quat().tolist()
            z=cdr.encode(x['source_ns'],pos,ori,cov);msg=deserialize_message(z,Odometry);assert msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu' and p.epoch(z)==x['source_ns']
            return z,pos,ori
        z,_,_=encode(boot,[0.]*36);maps.append((A,delivery,z))
        for x in selected:
            z,pos,ori=encode(x,cdr.COV);maps.append((M,x['delivery_ns'],z));mr.append(dict(source_ns=x['source_ns'],delivery_ns=x['delivery_ns'],record=dict(measurement=dict(position_m=pos,orientation_xyzw=ori))))
        br=dict(T_map_imu_at_bootstrap=boot['T'],source_ns=ts,validation_ids=ids,reference_assisted_upstream=mag,physical_frame_not_certified=True)
        plan.update(bootstrap_ns=ts,approval_ns=approval,approval_delivery_ns=delivery,clean_map_count=len(mr),dispositions=reasons,witness_indices=[x['index'] for x in witness],anchor_index=boot['index'],reserved_not_evaluated=True,scheduled_indices=[x['index'] for x in selected],max_delivery_lag_s=max((x['delivery_ns']-x['source_ns'])*1e-9 for x in selected),real_time_matcher_latency_certified=False,provisional_covariance=True,clock_policy='indexed_MAG4D' if mag else 'max_end_historical_C1')
        write(out/'schedule.json',dict(anchor=boot,witnesses=witness,observations=selected))
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));(out/'core.yaml').write_text(yaml.safe_dump(core))
    topics=[I,L]+([A,M] if arm=='M' else [])
    (out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in topics}))
    data=sorted(raw+maps,key=lambda x:(x[1],topics.index(x[0])));w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for n,t,z in data:w.write(n,z,t)
    del w
    assert list(p.rows(out/'bag'))==data
    new=p.fingerprint(data);assert all(new[n]==q[n] for n in q)
    write(out/'input.json',new);write(out/'plan.json',plan);write(out/'source.json',dict(arm='M050' if arm=='M' else 'H',source_bootstrap=br,map_rows=mr))
    write(out/'source-plan.json',dict(**info,shared_fingerprints=p.compact(q),formal_accuracy=False,promotion=False,source_roster_exact=True))
    print(plan,flush=True)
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
                assert hf.poll() is None and time.monotonic()-start<1550
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=0,estimator_alive=True,wall_s=time.monotonic()-start);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();p.write(o/'execution.json',ex)
    assert ex['estimator_exit']==0 and p.fingerprint(p.rows(bag))==q
def audit(out,base):
    d=out/'run';q=read(out/'input.json');src=read(out/'source.json');plan=read(out/'plan.json');s=read(d/'adapter_summary.json')
    assert full.s.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns'] and p.fingerprint(p.rows(out/'bag'))==q
    lio=full.traj(d/'lio_local.tum');tr=full.traj(d/'hf_local.tum')
    assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
    buf,mx=full.factor_audit(d,s);T,accepted,events,stats=full.map_audit(out,s,buf,src,plan)
    assert not s['heading_locked'] and len(buf['GNSS_fixed'])==0 and len(buf['LioAbsolute'])>0
    assert not (d/'gnss_received_ns.txt').exists()
    a=dict(stage='completed',dataset=plan['dataset'],scene=plan['scene'],arm=plan['arm'],actual_factors={k:len(buf[k]) for k in ('LioAbsolute','MapAbsolute','GNSS_fixed')},map_events=events,map_stats=stats,association_max_s=mx,max_gap_s=float(np.max(np.diff(tr[:,0]))),max_step_m=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1))),samples=len(tr),span_s=float(tr[-1,0]-tr[0,0]),source_plan=read(out/'source-plan.json'),plan=plan,formal_accuracy=False,promotion=False)
    if T is not None:a['actual_T_map_HF_world']=T.tolist()
    if plan['dataset']=='FPV2':
        h=read(base/'arm/input.json');assert all(q[x]==h[x] for x in (I,L))
        tr0=full.traj(base/'arm/run/hf_local.tum');ix,jx=np.intersect1d(tr[:,0],tr0[:,0],return_indices=True)[1:]
        assert len(ix)>0
        a.update(common_H_M_epochs=len(ix),H_M_difference_rms_m=float(np.sqrt(np.mean(np.sum((tr[ix,1:4]-tr0[jx,1:4])**2,axis=1)))),H_M_difference_not_accuracy=True)
    a['map_runtime_positive']=plan['arm']=='H' or len(accepted)>0
    write(out/'report.json',a);print(a,flush=True);assert a['map_runtime_positive']
if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='prepare':prep(*args[:3],*map(Path,args[3:]))
    elif mode=='replay':replay(Path(args[0]))
    elif mode=='audit':audit(*map(Path,args))
    else:raise ValueError(mode)
