"""Actual ROS/HF graph replay with synthetic absolute poses, no truth or map matcher.
Use archived Campus IMU/LIO CDR and prior no-GNSS HF as a *fabricated* map
track, add a prescribed offset and fixed transform. Never a precision benchmark.
"""
import collections as C,csv,hashlib,json,math,os,sqlite3,struct,subprocess,sys,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p2d'))
import fpv2_replay as d1
from r1_replay import start_gate
IMU='/livox/imu';LIO='/lio/odom';MAP='/map/fixture_pose';GNSS='/rtk/fixed'
def write(p,v):p.write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.file_digest(p.open('rb'),'sha256').hexdigest()
def epoch(b):
    s,n=struct.unpack_from('<iI',b,4)
    assert b[:4]==b'\0\1\0\0' and 0<=n<10**9
    return s*10**9+n
def rows(path):
    db,=path.glob('*.db3')
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        yield from c.execute('SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id ORDER BY m.timestamp,m.id')
def fingerprint(rs):
    h={};ts=C.defaultdict(list)
    for n,r,b in rs:
        h.setdefault(n,hashlib.sha256()).update(struct.pack('>QQ',r,len(b))+b);ts[n].append(epoch(b))
    return {n:dict(count=len(ts[n]),sha256=v.hexdigest(),header_ns=ts[n]) for n,v in h.items()}
def prepare(tape,prior,out):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    out.mkdir();r0=next(rows(tape/'no_gnss'))[1];end=r0+90*10**9
    data=[z for z in rows(tape/'no_gnss') if z[1]<end and (z[0]!=LIO or z[1]<end-300_000_000)]
    original=fingerprint(data);assert set(original)=={IMU,LIO}
    ref=np.loadtxt(prior/'replay/C00/hf_local.tum');assert np.isfinite(ref).all()
    R=Rotation.from_rotvec([0,0,.35]);tr=np.array([12.,-7.,2.]);delta=np.array([.20,0,0])
    maps=[];expected=[]
    for i in range(50):
        t=ref[0,0]+20+i
        k=np.searchsorted(ref[:,0],t);v=ref[k]
        n=int(round(v[0]*1e9));m=Odometry()
        m.header.stamp.sec=n//10**9;m.header.stamp.nanosec=n%10**9
        m.header.frame_id='synthetic_map_v1';m.child_frame_id='imu'
        z=v[1:4]+delta;q=(R*Rotation.from_quat(v[4:])).as_quat()
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,R.apply(z)+tr)
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,q)
        cov=[0.]*36
        for j in range(6):cov[j*7]=.0025 if j<3 else .0009
        kind='submit'
        if i==3:m.header.frame_id='wrong_frame';kind='wrong_frame'
        if i==6:cov[0]=0.;kind='invalid_covariance'
        if i==9:m.pose.pose.position.x+=10.;kind='innovation'
        m.pose.covariance=cov
        raw=serialize_message(m);maps.append((MAP,n+10_000_000,raw));expected.append(dict(epoch_ns=n,event=kind))
        if i==12:
            maps.append((MAP,n+12_000_000,raw));expected.append(dict(epoch_ns=n,event='nonmonotonic'))
    # Open old normalized metadata through the installed Jazzy reader. Copy
    # unchanged type declarations and all original sensor CDR byte-for-byte.
    rd=rb.SequentialReader();rd.open(rb.StorageOptions(uri=str(tape/'no_gnss'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    topics=rd.get_all_topics_and_types();assert {z.name for z in topics}=={IMU,LIO};del rd
    for arm in ('disabled','fixture'):
        p=out/arm;p.mkdir();r=p/'bag'
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(r),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for topic in topics:w.create_topic(topic)
        a=data
        if arm=='fixture':
            w.create_topic(rb.TopicMetadata(id=0,name=MAP,type='nav_msgs/msg/Odometry',serialization_format='cdr'))
            a=sorted(data+maps,key=lambda x:x[1])
        for n,rec,b in a:w.write(n,b,rec)
        del w
        fp=fingerprint(rows(r));assert all(fp[k]==original[k] for k in (IMU,LIO))
        if arm=='fixture':assert fp[MAP]['header_ns']==[z['epoch_ns'] for z in expected]
        cfg=yaml.safe_load((H.parent/'p2d2/adapter.yaml').read_text())
        v=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        # Preserve all original source policies and transport; map flags are the only new settings.
        v.update(enable_gnss=False,enable_map=arm=='fixture',map_fixture_only=arm=='fixture',
                 standalone_max_sigma_m=10.,output_dir=str((p/'run').resolve()))
        (p/'adapter.yaml').write_text(yaml.safe_dump(cfg))
        (p/'core.yaml').write_bytes((H.parent/'p2d2/core.yaml').read_bytes())
        qos={k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in fp}
        (p/'qos.yaml').write_text(yaml.safe_dump(qos))
        write(p/'input.json',dict(fingerprint=fp,expected=expected if arm=='fixture' else [],fixture_only=True))
    write(out/'fixture-provenance.json',dict(source='archived Campus no-GNSS R4 HF trajectory + prescribed 0.20m world x offset',not_independent=True,reference_used=False,fixture_binding=dict(yaw_rad=.35,translation_m=tr.tolist()),normalized_sensor_cdr_equal=True,seconds=90,imu_only_tail_s=.3,formal_admission=False))

def replay(p):
    import rclpy
    from rclpy.node import Node
    p=p.resolve();d=p/'run';d.mkdir();q=read(p/'input.json');d1.TOPICS=list(q['fingerprint'])
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    rclpy.init();node=Node('map1c1_graph_probe');hf=player=None;ex={}
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(p/'core.yaml'),'--params-file',str(p/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(p/'bag'),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(p/'qos.yaml'),'--topics',*d1.TOPICS],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            start_gate(node,(hf,player),p/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum'])
            assert not node.get_publishers_info_by_topic(GNSS) and not node.get_subscriptions_info_by_topic(GNSS)
            assert not node.get_publishers_info_by_topic('/rtk/fused_enu')
            if MAP not in d1.TOPICS: assert not node.get_subscriptions_info_by_topic(MAP)
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<180
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=player.returncode,estimator_alive=True);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();write(p/'execution.json',ex)
    assert ex['estimator_exit']==0 and fingerprint(rows(p/'bag'))==q['fingerprint']

def negatives(out):
    p=(out/'fixture').resolve()
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    cases={'fixture_missing':['adapter.map_fixture_only:=false'],
           'gnss_and_fixture':['adapter.enable_gnss:=true'],
           'fixture_without_map':['adapter.enable_map:=false']}
    results={}
    for name,params in cases.items():
        cmd=[str(exe),'--ros-args','--params-file',str(p/'core.yaml'),'--params-file',str(p/'adapter.yaml')]
        for v in params:cmd+=['-p',v]
        r=subprocess.run(cmd,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=25)
        (out/(name+'.log')).write_text(r.stdout)
        assert r.returncode==1 and 'requires explicit fixture-only map, GNSS disabled' in r.stdout
        results[name]=True
    write(out/'negative_configs.json',results)

def audit(out):
    reports={};trajs={}
    assert all(read(out/'negative_configs.json').values())
    for arm in ('disabled','fixture'):
        p=out/arm;d=p/'run';q=read(p/'input.json');s=read(d/'adapter_summary.json');fp=q['fingerprint']
        assert s['gnss_seen']==s['gnss_submitted']==s['global_samples']==0 and not s['heading_locked']
        assert s['lio_pending_at_shutdown']==0
        assert [int(x) for x in (d/'imu_received_ns.txt').read_text().splitlines()]==fp[IMU]['header_ns']
        lio=np.loadtxt(d/'lio_local.tum');assert len(lio)==len(fp[LIO]['header_ns']) and np.all(abs(lio[:,0]-np.array(fp[LIO]['header_ns'])*1e-9)<=1e-6)
        assert not (d/'gnss_received_ns.txt').exists()
        tr=np.loadtxt(d/'hf_local.tum');assert len(tr)>1000 and np.isfinite(tr).all() and np.all(np.diff(tr[:,0])>0)
        trajs[arm]=tr
        buf=C.defaultdict(list);maxdt=C.defaultdict(float)
        for line in (d/'hf.log').open(errors='replace'):
            if 'HF_DIAG_FACTOR,' in line:
                name,t,status,key,dt=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
                assert name in ('LioAbsolute','MapAbsolute'),name
                assert status=='buffered' and abs(float(dt))<=.0250001,(name,status,dt)
                buf[name].append(round(float(t)*1e6));maxdt[name]=max(maxdt[name],abs(float(dt)))
        assert len(buf['LioAbsolute'])==s['lio_submitted'] and len(set(buf['LioAbsolute']))==s['lio_submitted']
        if arm=='disabled':
            assert not buf['MapAbsolute'] and 'map_seen' not in s and not (d/'map_fixture_decisions.csv').exists()
        else:
            with (d/'map_fixture_decisions.csv').open() as f:v=list(csv.DictReader(f))
            actual=C.Counter((round(float(z['epoch'])*1e6),z['event']) for z in v)
            expected=C.Counter((round(z['epoch_ns']/1000),z['event']) for z in q['expected'])
            # Epoch conversion roundoff <=1 us: compare by event and ordered epoch to prevent duplicates.
            for event in {z['event'] for z in q['expected']}:
                aa=sorted(k for (k,e),n in actual.items() if e==event for _ in range(n))
                ee=sorted(k for (k,e),n in expected.items() if e==event for _ in range(n))
                assert len(aa)==len(ee) and all(abs(x-y)<=1 for x,y in zip(aa,ee)),(event,aa,ee)
            assert len(v)==len(q['expected'])==s['map_seen']==s['map_submitted']+s['map_rejected'] and s['map_pending']==0
            submitted=[z for z in v if z['event']=='submit'];assert len(submitted)==47==s['map_submitted']
            assert all(0<=float(z['process_state'])-float(z['epoch'])<=.50 and abs(float(z['witness'])-float(z['epoch']))<=.0250001 for z in submitted)
            a=sorted(round(float(z['epoch'])*1e6) for z in submitted);b=sorted(buf['MapAbsolute'])
            assert len(a)==len(b) and all(abs(x-y)<=1 for x,y in zip(a,b))
            assert "MapAbsolute covariance violated" not in (d/'hf.log').read_text(errors='replace')
        reports[arm]=dict(summary=s,factors={k:len(v) for k,v in buf.items()},max_association_s=dict(maxdt))
    a,b=trajs['disabled'],trajs['fixture'];sel=(a[:,0]>=b[0,0])&(a[:,0]<=b[-1,0])
    d=np.linalg.norm(a[sel,1:4]-np.column_stack([np.interp(a[sel,0],b[:,0],b[:,k]) for k in (1,2,3)]),axis=1)
    assert len(d)>1000 and .02<float(d.max())<.75 # controlled perturbation actually changes HF, bounded for fixture
    write(out/'summary.json',dict(passed=True,fixture_only=True,live_map_factor=True,real_map_accuracy=False,gnss_off=True,source_registration_qualified=False,promotion=False,arms=reports,max_controlled_trajectory_difference_m=float(d.max())))
if __name__=='__main__':
    mode=sys.argv[1];args=list(map(Path,sys.argv[2:]))
    if mode=='prepare':prepare(*args)
    elif mode=='replay':replay(*args)
    elif mode=='negatives':negatives(*args)
    elif mode=='audit':audit(*args)
    else:raise ValueError(mode)
