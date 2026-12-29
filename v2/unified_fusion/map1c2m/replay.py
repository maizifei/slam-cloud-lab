"""Full recorded Construction H2/M paired mechanism tests; no truth or GNSS.
B1 bootstrap is supplied at its historical approval tick rather than as a
preloaded HF pose. M observations receive explicit provisional isotropic noise.
"""
import collections as C,csv,hashlib,json,math,os,shutil,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation,Slerp
H=Path(__file__).resolve().parent;B=H.parent/'map1c2b'
sys.path.insert(0,str(B))
import baseline as b
import m_source_contract as ms
f=b.f;d1=b.d1
IMU=b.IMU;LIO=b.LIO;MAP='/map/prior_pose';ANCHOR='/map/prior_anchor';GNSS='/rtk/fixed'
MODES={'H2':None,'M025':(.25,.10),'M050':(.50,.20)}
RECEIPT=json.loads((H/'H_R1_CI_RECEIPT.json').read_text())
def stamp(m,t):m.header.stamp.sec=int(t//10**9);m.header.stamp.nanosec=int(t%10**9)
def compact(q):return {k:{x:y for x,y in v.items() if x!='header_ns'} for k,v in q.items()}
def config(p):
    c=yaml.safe_load(p.read_text());v=c['/rtk_hf_estimator']['ros__parameters']['adapter'];v.pop('output_dir');return c

def source_preflight(root,path):
    fixed=b.fetch('fixed',root);boot=b.read(B/'M_SOURCE_PREFLIGHT.json')
    assert b.sha(B/'B1_CI_REPORT.json')==boot['anchor_b1_report_sha256']=='41a327a965ae63fd3bdca12609200f28e5105e6b58eca5c74a06c2ddd9d97d81'
    assert b.sha(fixed/'map-replay.json')==boot['map_tape_sha256']
    ms.main(root,B/'B1_CI_REPORT.json',path)
    actual=b.read(path);assert actual.keys()==boot.keys()
    for k,v in boot.items():
        if k=='T_map_imu_at_bootstrap':assert np.allclose(actual[k],v,rtol=0,atol=1e-10)
        elif isinstance(v,float):assert math.isclose(actual[k],v,rel_tol=1e-10,abs_tol=1e-10)
        else:assert actual[k]==v,(k,actual[k],v)
    return fixed,boot

def semantic_audit(fixed,bag):
    """Decode ALL source messages; compare every ROS field and exact source/delivery stamp.
    Do not infer semantic equivalence from raw CDR hashes or ignore padding offsets.
    """
    import struct
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    i,iv,l,lv,_,keep,dispatch,numeric=b.preflight(fixed)
    counts={IMU:0,LIO:0};digests={k:hashlib.sha256() for k in counts}
    for n,rec,raw in f.rows(bag):
        assert n in counts
        k=counts[n]
        if n==IMU:
            assert k<len(i);t=i[k];z=iv[k]
            expected=Imu();stamp(expected,t);expected.header.frame_id='imu';expected.orientation_covariance[0]=-1.
            expected.linear_acceleration.x,expected.linear_acceleration.y,expected.linear_acceleration.z=map(float,z[:3])
            expected.angular_velocity.x,expected.angular_velocity.y,expected.angular_velocity.z=map(float,z[3:])
            actual=deserialize_message(raw,Imu);assert rec==t
        else:
            assert k<len(keep);idx=keep[k];t=l[idx];z=lv[idx]
            expected=Odometry();stamp(expected,t);expected.header.frame_id='lio_world';expected.child_frame_id='imu'
            expected.pose.pose.position.x,expected.pose.pose.position.y,expected.pose.pose.position.z=map(float,z[:3])
            expected.pose.pose.orientation.x,expected.pose.pose.orientation.y,expected.pose.pose.orientation.z,expected.pose.pose.orientation.w=map(float,z[3:])
            actual=deserialize_message(raw,Odometry);assert rec==dispatch[k]
        assert actual==expected,(n,k,t,'decoded ROS fields differ from locked numeric source')
        digests[n].update(struct.pack('>QQ',t,rec)+np.asarray(z,dtype='<f8').tobytes());counts[n]+=1
    assert counts=={IMU:len(i),LIO:len(keep)}
    return dict(all_decoded_ros_fields_exact=True,source_and_delivery_stamps_exact=True,counts=counts,semantic_numeric_and_delivery_sha256={n:h.hexdigest() for n,h in digests.items()},normalized_lio_numeric_sha256=numeric['normalized_lio_numeric_sha256'])

def common_prepare(root,out):
    """Build the only sensor bag for this round. Archive it including sqlite CDR."""
    b.prepare(root,out)
    fixed,_=source_preflight(root,out/'m_source_verified.json')
    diag=b.read(H/'B3_M_FAILURE_RECEIPT.json');old=diag['historical_H']
    q=b.read(out/'input.json')
    # Preserve historical numeric/config identity, NOT raw CDR identity across independent serialization.
    assert b.sha(out/'core.yaml')==RECEIPT['core_sha256'] and config(out/'adapter.yaml')==RECEIPT['normalized_adapter_config']
    for k in ('source-provenance.json','numeric-source-preflight.json','core.yaml'):
        assert b.sha(out/k)==old['file_hashes'][k],k
    assert all(q[k]['count']==old['fingerprints'][k]['count'] for k in (IMU,LIO))
    assert set(q)=={IMU,LIO}
    semantic=semantic_audit(fixed,out/'bag')
    files={p.relative_to(out).as_posix():b.sha(p) for p in sorted(out.rglob('*')) if p.is_file()}
    b.write(out/'shared_receipt.json',dict(semantic=semantic,fingerprints=compact(q),files=files,
        historical_raw_cdr_match={k:compact(q)[k]==old['fingerprints'][k] for k in (IMU,LIO)},
        historical_numeric_provenance_exact=True,raw_cdr_identity_scope='this R1 shared bag and H2/M025/M050 only',promotion=False))

def prepare(root,out,arm,common):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    assert arm in MODES
    receipt=b.read(common/'shared_receipt.json')
    assert receipt['semantic']['all_decoded_ros_fields_exact'] and receipt['semantic']['source_and_delivery_stamps_exact']
    actual_files={p.relative_to(common).as_posix():b.sha(p) for p in sorted(common.rglob('*')) if p.is_file() and p.name!='shared_receipt.json'}
    assert actual_files==receipt['files']
    shutil.copytree(common,out);(out/'run').mkdir(exist_ok=True)
    q=b.read(out/'input.json')
    assert compact(q)==receipt['fingerprints'] and f.fingerprint(f.rows(out/'bag'))==q
    assert config(out/'adapter.yaml')==RECEIPT['normalized_adapter_config']
    cfg=yaml.safe_load((out/'adapter.yaml').read_text());cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str((out/'run').resolve())
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg))
    fixed,boot=source_preflight(root,out.parent/'m_source_verified.json')
    assert b.sha(out/'core.yaml')==RECEIPT['core_sha256']
    shared_id=b.sha(common/'shared_receipt.json')
    if arm=='H2':
        b.write(out/'m_provenance.json',dict(arm=arm,shared_receipt_sha256=shared_id,identical_sensor_cdr=True,identity_scope='R1 shared bag only',gnss_off=True,map_off=True))
        return
    pos,rot=MODES[arm];cov=[0.]*36
    for k in range(6):cov[7*k]=pos*pos if k<3 else rot*rot
    def odom(t,T,covariance):
        m=Odometry();stamp(m,t);m.header.frame_id='prior_map';m.child_frame_id='imu'
        q=Rotation.from_matrix(T[:3,:3]).as_quat()
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,q)
        m.pose.covariance=covariance;return serialize_message(m)
    t0=boot['bootstrap_source_ns'];approve=boot['registration_delivery_ns']
    original=list(f.rows(out/'bag'));data=original+[(ANCHOR,approve,odom(t0,np.asarray(boot['T_map_imu_at_bootstrap']),[0.]*36))]
    tape=b.read(fixed/'map-replay.json');expected=[]
    for j in tape['maps']:
        v=j['record']['measurement'];t=int(j['source_ns']);d=int(j['delivery_ns'])
        data.append((MAP,d,odom(t,ms.pose(v['position_m']+v['orientation_xyzw']),cov)))
        expected.append(t)
    data.sort(key=lambda z:(z[1],z[0]!=IMU,z[0]!=LIO))
    # Reuse byte-identical IMU/LIO CDR and exact delivery timestamps.
    old=out/'bag';new=out/'merged';reader=rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=str(old),storage_id='sqlite3'),rb.ConverterOptions('',''))
    topics=reader.get_all_topics_and_types();assert {z.name for z in topics}=={IMU,LIO};del reader
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(new),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for z in topics:w.create_topic(z)
    for topic in (ANCHOR,MAP):w.create_topic(rb.TopicMetadata(id=0,name=topic,type='nav_msgs/msg/Odometry',serialization_format='cdr'))
    for topic,d,raw in data:w.write(topic,raw,d)
    del w
    merged=f.fingerprint(f.rows(new));assert all(merged[k]==q[k] for k in q) and merged[ANCHOR]['header_ns']==[t0] and merged[MAP]['header_ns']==expected
    # Use the merged path as written: renaming rosbag2 sqlite storage can invalidate relative metadata.
    shutil.rmtree(old);b.write(out/'input.json',merged)
    p=out/'adapter.yaml';cfg=yaml.safe_load(p.read_text());v=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    v.update(enable_map=True,map_fixture_only=False,map_recorded_prior_only=True,map_b1_report_sha256=boot['anchor_b1_report_sha256'])
    p.write_text(yaml.safe_dump(cfg));(out/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in merged}))
    b.write(out/'m_provenance.json',dict(arm=arm,gnss_off=True,map_off=False,bag='merged',shared_receipt_sha256=shared_id,identical_sensor_cdr=True,identity_scope='R1 shared bag only',bootstrap_ns=t0,approval_ns=approve,
         map_sha256=boot['map_sha256'],source_map_observations=len(expected),sigma_position_m=pos,sigma_rotation_rad=rot,
         covariance_provisional=True,independent_isotropic_blocks=True,calibrated_covariance=False,formal_accuracy_admission=False,promotion=False))
def negatives(p):
    # Refuse inactive/ambiguous map modes or GNSS + recorded map before graph startup.
    if b.read(p/'m_provenance.json')['map_off']:return
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    cases={'gnss_and_map':('adapter.enable_gnss:=true','Map-1-C2 requires one explicit map mode'),
           'double_mode':('adapter.map_fixture_only:=true','Map-1-C2 requires one explicit map mode'),
           'missing_mode':('adapter.map_recorded_prior_only:=false','Map-1-C2 requires one explicit map mode'),
           'bad_B1_receipt':('adapter.map_b1_report_sha256:=wrong','Map-1-C2 B1 receipt mismatch')}
    results={}
    for key,(param,expected) in cases.items():
        cmd=[str(exe),'--ros-args','--params-file',str(p/'core.yaml'),'--params-file',str(p/'adapter.yaml'),'-p',param]
        r=subprocess.run(cmd,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=25)
        (p/(key+'.log')).write_text(r.stdout);assert r.returncode==1 and expected in r.stdout,(key,r.returncode,r.stdout)
        results[key]=True
    b.write(p/'negative_configs.json',results)
def replay(p):
    import rclpy
    from rclpy.node import Node
    p=p.resolve();d=p/'run';q=b.read(p/'input.json');prov=b.read(p/'m_provenance.json');bag=p/prov.get('bag','bag')
    assert f.fingerprint(f.rows(bag))==q
    d1.TOPICS=list(q);env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    rclpy.init();node=Node('map1c2m_graph_probe');hf=player=None;ex={}
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(p/'core.yaml'),'--params-file',str(p/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(bag),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(p/'qos.yaml'),'--topics',*d1.TOPICS],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            b.start_gate(node,(hf,player),p/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum',d/'map_prior_received_ns.txt'])
            for topic in (GNSS,'/map/fixture_pose')+((MAP,ANCHOR) if prov['map_off'] else ()):
                assert not node.get_publishers_info_by_topic(topic) and not node.get_subscriptions_info_by_topic(topic)
            assert not node.get_publishers_info_by_topic('/rtk/fused_enu')
            b.write(p/'disabled-endpoints.json',dict(gnss_and_map_endpoints_absent=prov['map_off'],gnss_absent=True,fixture_absent=True))
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<700
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=0,estimator_alive=True,wall_s=time.monotonic()-start);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();b.write(p/'execution.json',ex)
    assert ex['estimator_exit']==0 and f.fingerprint(f.rows(bag))==q
def stats(x):
    x=np.asarray(x);assert len(x) and np.isfinite(x).all()
    return dict(n=len(x),median=float(np.median(x)),p95=float(np.quantile(x,.95)),max=float(x.max()),rms=float(np.sqrt(np.mean(x*x))))
def pose_row(r):return ms.pose([float(r[k]) for k in ('tx','ty','tz','qx','qy','qz','qw')])
def comparison(h,tr,first):
    # No trajectory alignment; timestamp-only comparison in HF's fixed world.
    s=(tr[:,0]>=h[0,0])&(tr[:,0]<=h[-1,0]);t=tr[s,0];a=tr[s];assert len(t)>10000
    v=np.column_stack([np.interp(t,h[:,0],h[:,k]) for k in (1,2,3)])
    d=np.linalg.norm(a[:,1:4]-v,axis=1)
    out=dict(full_xyz_difference_m=stats(d))
    if first is not None:
        out.update(pre_map_xyz_difference_m=stats(d[t<first]),post_map_xyz_difference_m=stats(d[t>=first]))
    return out
def audit(p,prior):
    d=p/'run';q=b.read(p/'input.json');prov=b.read(p/'m_provenance.json');s=b.read(d/'adapter_summary.json')
    assert all(b.sha(prior/k)==v for k,v in RECEIPT['files'].items())
    h=np.loadtxt(prior/'run/hf_local.tum');tr=np.loadtxt(d/'hf_local.tum')
    assert len(tr)>10000 and np.isfinite(tr).all() and np.all(np.diff(tr[:,0])>0)
    if prov['map_off']:
        b.audit(p)
        cmp=comparison(h,tr,None)
        report=dict(stage='Map-1-C2-B3-H2',summary=s,comparison_to_historical_H=cmp,identical_cdr_within_R1=True,historical_raw_cdr_identity_claim=False,gnss_off=True,map_off=True,passed=cmp['full_xyz_difference_m']['rms']<=.10,promotion=False)
        b.write(p/'m_report.json',report);assert report['passed'];return
    assert all(b.read(p/'negative_configs.json').values())
    assert s['gnss_seen']==s['gnss_submitted']==s['global_samples']==0 and not s['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
    assert s['lio_pending_at_shutdown']==s['map_pending']==0 and b.read(p/'disabled-endpoints.json')['gnss_absent']
    assert [int(x) for x in (d/'imu_received_ns.txt').read_text().splitlines()]==q[IMU]['header_ns']
    lio=np.loadtxt(d/'lio_local.tum');assert len(lio)==s['lio_received']==len(q[LIO]['header_ns']) and np.all(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9)<=1e-6)
    assert [int(x) for x in (d/'map_prior_received_ns.txt').read_text().splitlines()]==q[MAP]['header_ns']
    a=list(csv.DictReader((d/'map_prior_anchor.csv').open()));assert [x['event'] for x in a]==['capture','received','bound']
    c,z,anchor=a;t0=prov['bootstrap_ns']*1e-9;approval=prov['approval_ns']*1e-9
    assert all(int(x['source_ns'])==prov['bootstrap_ns'] for x in a)
    assert float(c['lo_s'])<=t0<=float(c['hi_s']) and 0<float(c['hi_s'])-float(c['lo_s'])<=.075
    assert float(c['state_s'])<approval<=float(anchor['state_s'])<=approval+.50
    W,M,A=map(pose_row,a);expected=np.asarray(b.read(B/'M_SOURCE_PREFLIGHT.json')['T_map_imu_at_bootstrap'])
    assert np.max(abs(M-expected))<1e-8 and np.max(abs(A@W-M))<1e-8
    decisions=list(csv.DictReader((d/'map_prior_decisions.csv').open()));counts=C.Counter(x['event'] for x in decisions)
    assert len(decisions)==s['map_seen']==len(q[MAP]['header_ns'])==sum(counts.values())==s['map_submitted']+s['map_rejected']
    expected_epochs=np.array(q[MAP]['header_ns'])*1e-9;actual=np.array([float(x['epoch']) for x in decisions]);assert np.all(abs(actual-expected_epochs)<=1e-6)
    accepted=[x for x in decisions if x['event']=='submit']
    assert all(0<=float(x['process_state'])-float(x['epoch'])<=.50 and abs(float(x['witness'])-float(x['epoch']))<=.0250001 for x in accepted)
    assert all(abs(float(x['sigma_pos'])-prov['sigma_position_m'])<1e-12 and abs(float(x['sigma_rot'])-prov['sigma_rotation_rad'])<1e-12 for x in accepted)
    buf=C.defaultdict(list);maxdt=C.defaultdict(float)
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_DIAG_FACTOR,' in line:
            n,t,status,key,ds=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert n in ('LioAbsolute','MapAbsolute') and status=='buffered' and abs(float(ds))<=.0250001
            buf[n].append(round(float(t)*1e6));maxdt[n]=max(maxdt[n],abs(float(ds)))
    assert len(buf['LioAbsolute'])==len(set(buf['LioAbsolute']))==s['lio_submitted'] and s['lio_submitted']>.98*len(lio)
    assert len(buf['MapAbsolute'])==len(set(buf['MapAbsolute']))==s['map_submitted']==len(accepted)
    assert all(abs(x-y)<=1 for x,y in zip(sorted(buf['MapAbsolute']),sorted(round(float(x['epoch'])*1e6) for x in accepted)))
    innovations=list(csv.DictReader((d/'map_prior_innovation.csv').open()))
    assert len(innovations)==counts['submit']+counts['innovation'] and sum(int(x['pass']) for x in innovations)==counts['submit']
    assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in innovations)
    cmp=comparison(h,tr,float(accepted[0]['process_state'])) if accepted else comparison(h,tr,None)
    gates=dict(exact_callbacks=True,one_time_same_run_bootstrap_binding=True,provisional_covariance_only=True,exact_factor_receipts=True,
        factor_coverage=counts['submit']>=100)
    report=dict(stage='Map-1-C2-B3-'+prov['arm'],passed=all(gates.values()),checks=gates,summary=s,events=dict(counts),factors={k:len(v) for k,v in buf.items()},max_association_s=dict(maxdt),
        T_map_world=A.tolist(),comparison_to_historical_H=cmp,first_map_submit_state_s=float(accepted[0]['process_state']) if accepted else None,innovation_position_m=stats([float(x['position_m']) for x in innovations]) if innovations else None,
        innovation_rotation_rad=stats([float(x['rotation_rad']) for x in innovations]) if innovations else None,gnss_off=True,real_recorded_map_pose=True,live_frontend=False,calibrated_covariance=False,
        same_run_binding=True,formal_accuracy_admission=False,promotion=False)
    b.write(p/'m_report.json',report);print(json.dumps(report,indent=2));assert report['passed'],gates
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='common':common_prepare(Path(sys.argv[2]),Path(sys.argv[3]))
    elif mode=='prepare':prepare(Path(sys.argv[2]),Path(sys.argv[3]),sys.argv[4],Path(sys.argv[5]))
    elif mode=='replay':
        p=Path(sys.argv[2]);negatives(p);replay(p)
    elif mode=='audit':audit(Path(sys.argv[2]),Path(sys.argv[3]))
    else:raise ValueError(mode)
