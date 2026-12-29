"""C3-B2 actual ROS graph smoke; source-locked CDR, no query truth or promotion."""
import collections as C,csv,json,os,shutil,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
import plan as p
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map1c2m'))
import replay as m
b=m.b;d1=m.d1
IMU,LIO,GNSS,MAP,ANCHOR=p.IMU,p.LIO,p.GNSS,p.MAP,p.ANCHOR
TYPES={IMU:'sensor_msgs/msg/Imu',LIO:'nav_msgs/msg/Odometry',GNSS:'sensor_msgs/msg/NavSatFix',MAP:'nav_msgs/msg/Odometry',ANCHOR:'nav_msgs/msg/Odometry'}
PRIORITY={n:i for i,n in enumerate((IMU,LIO,ANCHOR,MAP,GNSS))}
def ordered(rows):return sorted(rows,key=lambda x:(x[1],PRIORITY[x[0]]))
def prepare(root,shared,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix
    from rclpy.serialization import serialize_message,deserialize_message
    out.mkdir(parents=True)
    fixed,boot=m.source_preflight(root,out/'m_source_verified.json')
    P,raw,gs,ms,boot2=p.compute(fixed,shared);assert P==p.read(H/'LOCAL_PLAN.json') and boot==boot2
    # Receipt compares every source message in the archived shared bag.
    assert m.semantic_audit(fixed,shared/'bag')==p.read(shared/'shared_receipt.json')['semantic']
    geo=p.read(fixed/'georef.json');gnss_cov=[.04,0.,0.,0.,.04,0.,0.,0.,.09]
    def serialize(msg):
        v=serialize_message(msg);assert deserialize_message(v,type(msg))==msg;return v
    def odom(t,T,cov):
        z=Odometry();m.stamp(z,t);z.header.frame_id='prior_map';z.child_frame_id='imu'
        z.pose.pose.position.x,z.pose.pose.position.y,z.pose.pose.position.z=map(float,T[:3,3])
        q=Rotation.from_matrix(T[:3,:3]).as_quat()
        z.pose.pose.orientation.x,z.pose.pose.orientation.y,z.pose.pose.orientation.z,z.pose.pose.orientation.w=map(float,q)
        z.pose.covariance=cov;return serialize(z)
    def fix(x,kind=None):
        z=NavSatFix();m.stamp(z,int(x['source_ns']));z.header.frame_id='gnss_antenna';z.status.status=0;z.status.service=0
        z.latitude,z.longitude,z.altitude=map(float,x['lat_lon_h']);z.position_covariance=gnss_cov
        z.position_covariance_type=2
        if kind=='gnss_bad_frame':z.header.frame_id='imu'
        if kind=='gnss_bad_status':z.status.status=-1
        if kind=='gnss_bad_covariance':z.position_covariance[0]=1.
        return serialize(z)
    anchor=odom(P['bootstrap_ns'],np.array(boot['T_map_imu_at_bootstrap']),[0.]*36)
    cov=[0.]*36
    for k in range(6):cov[7*k]=.25 if k<3 else .04
    grow=[(GNSS,int(x['delivery_ns']),fix(x)) for x in gs]
    maps=[]
    for x in ms:
        v=x['record']['measurement'];maps.append((MAP,int(x['delivery_ns']),odom(int(x['source_ns']),m.ms.pose(v['position_m']+v['orientation_xyzw']),cov)))
    base=raw+grow
    clean=base+[(ANCHOR,P['approval_ns'],anchor)]+maps
    ga=base+[(ANCHOR,P['approval_ns'],anchor)]
    injected=[]
    for z in P['probes']:
        k=z['kind'];t=z['delivery_ns']
        if k=='anchor_duplicate':r=ANCHOR, t, anchor
        elif k=='map_duplicate':r=MAP,t,maps[z['index']][2]
        else:r=GNSS,t,grow[z['index']][2] if k in ('gnss_duplicate','gnss_stale') else fix(gs[z['index']],k)
        assert p.epoch(r[2])==z['source_ns'];injected.append(r)
    probe=base+[(ANCHOR,P['delayed_anchor_delivery_ns'],anchor)]+maps+injected
    bags={}
    for arm,data in zip(p.ARMS,(clean,ga,probe)):
        o=out/arm;o.mkdir();data=ordered(data);bag=o/'bag';w=rb.SequentialWriter()
        w.open(rb.StorageOptions(uri=str(bag),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for n in TYPES:
            if any(r[0]==n for r in data):w.create_topic(rb.TopicMetadata(id=0,name=n,type=TYPES[n],serialization_format='cdr'))
        for n,t,v in data:w.write(n,v,t)
        del w
        actual=list(p.rows(bag));assert actual==data
        q=p.fingerprint(actual);assert all(p.compact(q)[k]==v for k,v in P['imu_lio_fingerprints'].items())
        p.write(o/'input.json',q);p.write(o/'plan.json',P);p.write(o/'georef.json',geo)
        p.write(o/'source.json',dict(arm=arm,gnss_rows=gs,source_bootstrap=boot,raw_identity=True,provisional_covariance=True,query_truth_read=False,promotion=False))
        cfg=yaml.safe_load((shared/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        joint=arm!='G-anchor';a.update(enable_gnss=True,enable_map=joint,map_recorded_prior_only=joint,
            map_fixture_only=False,map_b1_report_sha256=boot['anchor_b1_report_sha256'],
            joint_map_enu_mode='joint' if joint else 'anchor_only',joint_georef_sha256=p.sha(fixed/'georef.json'),joint_gnss_tape_sha256=p.sha(fixed/'gnss.json'))
        a['output_dir']='REPLAY_OUTPUT_DIR';(o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(shared/'core.yaml',o/'core.yaml')
        (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in q}))
        bags[arm]=actual
    assert [x for x in bags['J-clean'] if x[0]!=MAP]==bags['G-anchor']
    restored=[(n,P['approval_ns'],v) if n==ANCHOR else (n,t,v) for n,t,v in bags['J-probe'] if (n,t,v) not in injected]
    assert ordered(restored)==bags['J-clean']
    p.write(out/'prepare-report.json',dict(plan=P,all_rows_exact=True,clean_gnss_cdr_identical=True,probe_original_cdr_identical=True,bags={k:p.compact(p.fingerprint(v)) for k,v in bags.items()},promotion=False))
def replay(o):
    import rclpy
    from rclpy.node import Node
    o=o.resolve();d=o/'run';d.mkdir();q=p.read(o/'input.json');bag=o/'bag'
    assert p.fingerprint(p.rows(bag))==q
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str(d)
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    d1.TOPICS=list(q);env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    rclpy.init();node=Node('map1c3b2_graph_probe');hf=player=None;ex={}
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(o/'core.yaml'),'--params-file',str(o/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(bag),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(o/'qos.yaml'),'--topics',*d1.TOPICS],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            b.start_gate(node,(hf,player),o/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum',d/'map_prior_received_ns.txt'])
            for k in ('/map/fixture_pose',)+((MAP,) if MAP not in q else ()):
                assert not node.get_publishers_info_by_topic(k) and not node.get_subscriptions_info_by_topic(k)
            assert len(node.get_publishers_info_by_topic('/rtk/fused_enu'))==1
            p.write(o/'endpoints.json',dict(fixture_absent=True,anchor_only_map_absent=MAP not in q,fused_enu_present=True))
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<180
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=0,estimator_alive=True,wall_s=time.monotonic()-start);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();p.write(o/'execution.json',ex)
    assert ex['estimator_exit']==0 and p.fingerprint(p.rows(bag))==q
def csvrows(path):
    with path.open() as f:return list(csv.DictReader(f))
def nsrows(path):return list(map(int,path.read_text().splitlines()))
def audit(o,*,diagnostic_low_map_count=False):
    d=o/'run';q=p.read(o/'input.json');P=p.read(o/'plan.json');src=p.read(o/'source.json');arm=src['arm'];s=p.read(d/'adapter_summary.json');geo=p.read(o/'georef.json')
    assert nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns'] and nsrows(d/'gnss_received_ns.txt')==q[GNSS]['header_ns']
    tr=np.loadtxt(d/'hf_local.tum');lio=np.loadtxt(d/'lio_local.tum')
    assert len(tr)>1000 and np.isfinite(tr).all() and np.all(np.diff(tr[:,0])>0)
    assert len(lio)==s['lio_received']==q[LIO]['count'] and np.all(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9)<=1e-6)
    assert s['lio_pending_at_shutdown']==0
    anchors=csvrows(d/'map_prior_anchor.csv');expected=['capture','received','bound']+(['reject_epoch_or_duplicate'] if arm=='J-probe' else [])
    assert [x['event'] for x in anchors]==expected
    assert all(int(x['source_ns'])==P['bootstrap_ns'] for x in anchors)
    c,z,a=anchors[:3];W,M,A=map(m.pose_row,(c,z,a));T=np.array(src['source_bootstrap']['T_map_imu_at_bootstrap'])
    t0=P['bootstrap_ns']*1e-9;delivery=(P['delayed_anchor_delivery_ns'] if arm=='J-probe' else P['approval_ns'])*1e-9
    assert float(c['lo_s'])<=t0<=float(c['hi_s']) and 0<float(c['hi_s'])-float(c['lo_s'])<=.075
    assert float(c['state_s'])<delivery and abs(float(a['state_s'])-delivery)<=.075
    assert np.max(abs(M-T))<1e-8 and np.max(abs(A@W-M))<1e-8
    lines=(d/'joint_enu_world.txt').read_text().splitlines();E=np.array([list(map(float,x.split())) for x in lines[1:]])
    assert E.shape==(4,4) and np.max(abs(E-np.array(geo['T_enu_map'])@A))<1e-8
    assert abs(float(lines[0])-float(a['state_s']))<1e-6 and p.read(d/'enu_origin.json')==geo['origin_lat_lon_ellipsoid_h']
    assert s['joint_bound'] and s['joint_bind_count']==1 and not s['heading_locked'] and s['global_samples']>0
    assert s['joint_pending_at_shutdown']==0 and s['joint_shutdown_trace_ok']
    life=csvrows(d/'joint_gnss_lifecycle.csv');counts=C.Counter(x['event'] for x in life)
    inputs={'queue','recovery_wait','invalid_frame_status_pose_covariance','before_approval','outside_support','nonmonotonic','queue_full'}
    rejects={'expired','no_graph_or_state_bracket','terminal_pending','terminal_unbound'}
    assert set(counts)<=inputs|rejects|{'bind','submit'} and counts['bind']==1
    assert [int(x['source_ns']) for x in life if x['event'] in inputs]==q[GNSS]['header_ns']
    cb=lambda events:C.Counter(int(x['source_ns']) for x in life if x['event'] in events)
    assert cb({'queue'})==cb(rejects|{'submit'})
    nbad=sum(counts[k] for k in inputs-{'queue','recovery_wait'});nproc=sum(counts[k] for k in rejects)
    assert s['gnss_seen']==q[GNSS]['count']==counts['queue']+counts['recovery_wait']+nbad
    assert s['gnss_waiting']==counts['recovery_wait'] and s['gnss_admitted']==counts['queue']
    assert s['joint_input_rejected']==nbad and s['joint_process_rejected']==nproc and s['gnss_rejected']==nbad+nproc
    assert s['gnss_submitted']==s['gnss_matched']==counts['submit'] and counts['submit']>=.9*P['clean_gnss_count']
    assert cb({'terminal_pending'})==C.Counter({P['terminal_fix_ns']:1}) and counts['terminal_unbound']==0 and s['joint_terminal_rejected']==1
    bind=next(i for i,x in enumerate(life) if x['event']=='bind');assert not any(x['event']=='submit' for x in life[:bind])
    sub=[x for x in life if x['event']=='submit'];sources={int(x['source_ns']):x for x in src['gnss_rows']}
    pre={int(x['source_ns']) for x in life[:bind] if x['event']=='queue'}
    assert (bool(pre & set(cb({'submit'}))) if arm=='J-probe' else not pre)
    if arm=='J-probe':
        exp={'gnss_duplicate':'nonmonotonic','gnss_stale':'outside_support','gnss_bad_frame':'invalid_frame_status_pose_covariance','gnss_bad_status':'invalid_frame_status_pose_covariance','gnss_bad_covariance':'invalid_frame_status_pose_covariance'}
        want=C.Counter((x['source_ns'],exp[x['kind']]) for x in P['probes'] if x['kind'] in exp)
        got=C.Counter((int(x['source_ns']),x['event']) for x in life if x['event'] in inputs-{'queue','recovery_wait'})
        assert got==want,(got,want)
    else:assert nbad==0
    R=E[:3,:3];cov=R.T@np.diag([.04,.04,.09])@R
    sigma=np.sqrt(np.diag(cov)+np.abs(cov-np.diag(np.diag(cov))).sum(axis=1));assert np.linalg.eigvalsh(np.diag(sigma*sigma)-cov).min()>=-1e-12
    innovation=[]
    for x in sub:
        t=int(x['source_ns']);ts=t*1e-9;age=float(x['state_s'])-ts
        assert .08-1e-6<=age<=.50+1e-6 and abs(float(x['graph_key_witness_s'])-ts)<=.0250001
        z,pred,sig=(np.array([float(x[k+a]) for a in 'xyz']) for k in ('z','p','s'))
        assert np.max(abs(z-R.T@(np.array(sources[t]['position_m'])-E[:3,3])))<1e-5
        assert np.max(abs(sig-sigma))<1e-9 and np.isfinite(pred).all()
        innovation.append(float(np.linalg.norm(z-pred)))
    dec=[];accepted=[];innov=[];mc=C.Counter()
    if MAP in q:
        assert nsrows(d/'map_prior_received_ns.txt')==q[MAP]['header_ns']
        assert s['map_pending']==0;dec=csvrows(d/'map_prior_decisions.csv');mc=C.Counter(x['event'] for x in dec)
        assert len(dec)==s['map_seen']==q[MAP]['count']==s['map_submitted']+s['map_rejected']
        assert np.all(abs(np.array([float(x['epoch']) for x in dec])-np.array(q[MAP]['header_ns'])*1e-9)<=1e-6)
        accepted=[x for x in dec if x['event']=='submit'];assert len(accepted)==s['map_submitted']
        # Keep the original acceptance floor. An explicit diagnostic can audit
        # the integrity of a failed low-coverage stress arm, never admit it.
        if diagnostic_low_map_count:assert 0<s['map_submitted']<20
        else:assert s['map_submitted']>=20
        for x in accepted:
            assert 0<=float(x['process_state'])-float(x['epoch'])<=.50 and abs(float(x['witness'])-float(x['epoch']))<=.0250001
            assert abs(float(x['sigma_pos'])-.5)<1e-12 and abs(float(x['sigma_rot'])-.2)<1e-12
        innov=csvrows(d/'map_prior_innovation.csv')
        assert len(innov)==mc['submit']+mc['innovation'] and sum(int(x['pass']) for x in innov)==mc['submit']
        assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in innov)
        if arm=='J-probe':
            du=next(x['source_ns']*1e-9 for x in P['probes'] if x['kind']=='map_duplicate')
            assert sum(x['event']=='nonmonotonic' and abs(float(x['epoch'])-du)<1e-6 for x in dec)==1
        else:assert mc['nonmonotonic']==0
    else:
        assert 'map_seen' not in s and not (d/'map_prior_received_ns.txt').exists() and p.read(o/'endpoints.json')['anchor_only_map_absent']
    buf=C.defaultdict(list);maxdt=C.defaultdict(float)
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_DIAG_FACTOR,' in line:
            n,t,status,key,ds=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','MapAbsolute','GNSS_fixed') and status=='buffered' and abs(float(ds))<=.0250001
            buf[n].append(round(float(t)*1e6));maxdt[n]=max(maxdt[n],abs(float(ds)))
    assert len(buf['LioAbsolute'])==len(set(buf['LioAbsolute']))==s['lio_submitted'] and s['lio_submitted']>.98*len(lio)
    for n,epochs in [('MapAbsolute',[round(float(x['epoch'])*1e6) for x in accepted]),('GNSS_fixed',[round(int(x['source_ns'])/1e3) for x in sub])]:
        assert len(buf[n])==len(set(buf[n]))==len(epochs) and all(abs(x-y)<=1 for x,y in zip(sorted(buf[n]),sorted(epochs)))
    report=dict(stage='Map-1-C3-B2',arm=arm,passed=True,summary=s,fingerprints=p.compact(q),events=dict(counts),map_events=dict(mc),factor_receipts={k:len(v) for k,v in buf.items()},
        graph_association_max_s=dict(maxdt),prebind_queued=len(pre),prebind_later_submitted=len(pre & set(cb({'submit'}))),T_map_world=A.tolist(),T_enu_world=E.tolist(),
        gnss_innovation_m=m.stats(innovation),map_innovation_position_m=m.stats([float(x['position_m']) for x in innov]) if innov else None,
        map_innovation_rotation_rad=m.stats([float(x['rotation_rad']) for x in innov]) if innov else None,hf_samples=len(tr),covariance_qualified=False,
        live_frontend=False,query_truth_read=False,formal_accuracy_admission=False,promotion=False)
    if diagnostic_low_map_count:
        assert MAP in q and 0<s['map_submitted']<20
        report.update(diagnostic_low_map_count=True,map_count_screen_pass=False,integrity_only=True)
    p.write(o/'report.json',report);print(json.dumps(report,indent=2))
def compare(root,out):
    d={k:p.read(root/k/'arm/report.json') for k in p.ARMS};assert all(v['passed'] for v in d.values())
    for k in (IMU,LIO):assert len({x['fingerprints'][k]['sha256'] for x in d.values()})==1
    assert d['J-clean']['fingerprints'][GNSS]==d['G-anchor']['fingerprints'][GNSS]
    tr={k:np.loadtxt(root/k/'arm/run/hf_local.tum') for k in p.ARMS}
    def diff(a,b):
        a,b=tr[a],tr[b];a=a[(a[:,0]>=b[0,0])&(a[:,0]<=b[-1,0])];assert len(a)>1000
        return m.stats(np.linalg.norm(a[:,1:4]-np.column_stack([np.interp(a[:,0],b[:,0],b[:,i]) for i in (1,2,3)]),axis=1))
    out.parent.mkdir(parents=True,exist_ok=True);p.write(out,dict(stage='Map-1-C3-B2',passed=True,reports=d,
       joint_vs_g_anchor_fixed_world_difference_m=diff('J-clean','G-anchor'),probe_vs_clean_fixed_world_difference_m=diff('J-probe','J-clean'),
       exact_sensor_CDR=True,exact_clean_GNSS_CDR=True,no_trajectory_alignment=True,formal_accuracy_admission=False,promotion=False))
if __name__=='__main__':
    command=sys.argv[1];args=list(map(Path,sys.argv[2:]));{'prepare':prepare,'replay':replay,'audit':audit,'compare':compare}[command](*args)
