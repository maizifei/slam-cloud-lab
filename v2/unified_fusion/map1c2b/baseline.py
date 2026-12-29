"""Recorded Construction H (IMU+LIO+HF, both absolute sources off).
No map observations, GNSS, query reference, live frontend, or accuracy claim.
"""
import bisect, collections, json, math, os, subprocess, sys, time
from pathlib import Path
import numpy as np
import yaml
H=Path(__file__).resolve().parent;U=H.parent;R=H.parents[2]
sys.path.insert(0,str(U/'map0'))
from audit_construction import fetch,ck,LOCK,read,write,sha
sys.path.insert(0,str(U/'map1c1'))
import fixture as f
from r1_replay import start_gate
import fpv2_replay as d1
IMU='/livox/imu';LIO='/lio/odom'
def parse(p,n):
    rows=[z.split() for z in p.read_text().splitlines()]
    t=[int(z[0]) for z in rows];vals=[[float(x) for x in z[1:]] for z in rows]
    assert all(a<b for a,b in zip(t,t[1:])) and all(len(z)==n and all(map(math.isfinite,z)) for z in vals)
    return t,vals
def prepare(root,out):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Imu
    from nav_msgs.msg import Odometry
    fixed=fetch('fixed',root)
    ck(fixed/'sensor/local.txt',LOCK['local_sha256']);ck(fixed/'sensor/imu.txt',LOCK['imu_tape_sha256'])
    i,iv=parse(fixed/'sensor/imu.txt',6);l,lv=parse(fixed/'sensor/local.txt',7)
    assert len(i)==119819 and len(l)==5867
    assert 8.<np.linalg.norm(np.array(iv[:200])[:,:3],axis=1).mean()<12.
    receipt=read(fixed/'sensor/live-receipt.json');boot=int(receipt['bootstrap_source_ns']);assert boot in l
    keep=[k for k,t in enumerate(l) if t+80_000_000<=i[-1]]
    # Explicit real IMU support, no synthetic tail. Reuse archived historical 50ms LIO delivery.
    dispatch=[i[bisect.bisect_left(i,l[k]+50_000_000)] for k in keep]
    out.mkdir(parents=True);d=out/'run';d.mkdir()
    def stamp(m,t):m.header.stamp.sec=int(t//10**9);m.header.stamp.nanosec=int(t%10**9)
    data=[]
    for t,z in zip(i,iv):
        m=Imu();stamp(m,t);m.header.frame_id='imu';m.orientation_covariance[0]=-1.
        m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=z[:3]
        m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=z[3:];data.append((t,IMU,serialize_message(m)))
    for k,rec in zip(keep,dispatch):
        t=l[k];z=lv[k];assert abs(np.linalg.norm(z[3:])-1)<1e-5
        m=Odometry();stamp(m,t);m.header.frame_id='lio_world';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=z[:3]
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=z[3:]
        data.append((rec,LIO,serialize_message(m)))
    data.sort(key=lambda z:(z[0],z[1]!=IMU))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,t in ((IMU,'sensor_msgs/msg/Imu'),(LIO,'nav_msgs/msg/Odometry')):
        w.create_topic(rb.TopicMetadata(id=0,name=n,type=t,serialization_format='cdr'))
    for rec,n,raw in data:w.write(n,raw,rec)
    del w
    q=f.fingerprint(f.rows(out/'bag'));assert set(q)=={IMU,LIO} and q[IMU]['header_ns']==i and q[LIO]['header_ns']==[l[k] for k in keep]
    write(out/'input.json',q)
    # Use RTK-SLAM experiment's physical frame and IMU parameters, with
    # explicit native timing and both absolute sources disabled.
    subprocess.run([sys.executable,str(R/'scripts/render_params.py'),str(R/'config/rtk_slam/experiment.yaml'),str(out/'adapter.yaml'),str(d.resolve()),'baseline'],check=True)
    cfg=yaml.safe_load((out/'adapter.yaml').read_text());v=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    v.update(enable_gnss=False,enable_map=False,map_fixture_only=False,gnss_gate_profile='native_10hz',
        gnss_rate_hz=10.,gnss_quality_mode='off',gnss_covariance_policy='causal_report_history',
        factor_delay_s=.08,alignment_policy='baseline',c1_diagnostics=True)
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));(out/'core.yaml').write_bytes((R/'config/rtk_slam/hf_core.yaml').read_bytes())
    (out/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in (IMU,LIO)}))
    write(out/'source-provenance.json',dict(imu_sha256=sha(fixed/'sensor/imu.txt'),lio_sha256=sha(fixed/'sensor/local.txt'),
        imu_count=len(i),lio_archived_count=len(l),lio_replayed_count=len(keep),explicit_tail_omitted=[z for z in l if z+80_000_000>i[-1]],
        bootstrap_ns=boot,lio_delivery_ns=50_000_000,factor_delay_ns=80_000_000,live_frontend=False,normalized_from_recorded_numeric_source=True,raw_cdr_identity_claim=False,query_truth_read=False,map_used=False,gnss_used=False))
def replay(p):
    import rclpy
    from rclpy.node import Node
    p=p.resolve();d=p/'run';q=read(p/'input.json');assert set(q)=={IMU,LIO}
    assert f.fingerprint(f.rows(p/'bag'))==q
    d1.TOPICS=[IMU,LIO]
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    rclpy.init();node=Node('map1c2b3_graph_probe');hf=player=None;ex={}
    with (d/'hf.log').open('w') as hl,(d/'player.log').open('w') as pl:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(p/'core.yaml'),'--params-file',str(p/'adapter.yaml'),'-r','/imu_topic:='+IMU],env=env,stdout=hl,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(p/'bag'),'--rate','1','--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(p/'qos.yaml'),'--topics',IMU,LIO],stdout=pl,stderr=subprocess.STDOUT,start_new_session=True)
            start_gate(node,(hf,player),p/'startup_gate.json',[d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum'])
            assert all(not node.get_publishers_info_by_topic(t) and not node.get_subscriptions_info_by_topic(t) for t in ('/rtk/fixed','/map/fixture_pose'))
            assert not node.get_publishers_info_by_topic('/rtk/fused_enu')
            write(p/'disabled-endpoints.json',dict(gnss_and_map_endpoints_absent=True))
            start=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None and time.monotonic()-start<700
                time.sleep(.15)
            assert player.returncode==0 and hf.poll() is None
            ex.update(player_exit=player.returncode,estimator_alive=True,wall_s=time.monotonic()-start);time.sleep(6)
        finally:
            d1.stop(player);ex['estimator_exit']=d1.stop(hf);node.destroy_node();rclpy.shutdown();write(p/'execution.json',ex)
    assert ex['estimator_exit']==0 and f.fingerprint(f.rows(p/'bag'))==q
def audit(p):
    d=p/'run';q=read(p/'input.json');s=read(d/'adapter_summary.json');prov=read(p/'source-provenance.json')
    assert read(p/'disabled-endpoints.json')['gnss_and_map_endpoints_absent'] and s['gnss_seen']==s['gnss_submitted']==s['global_samples']==0
    assert not s['heading_locked'] and 'map_seen' not in s and not (d/'gnss_received_ns.txt').exists() and not (d/'map_fixture_decisions.csv').exists()
    assert [int(x) for x in (d/'imu_received_ns.txt').read_text().splitlines()]==q[IMU]['header_ns']
    lio=np.loadtxt(d/'lio_local.tum');t=np.array(q[LIO]['header_ns'])*1e-9
    assert len(lio)==len(t)==s['lio_received'] and np.all(abs(lio[:,0]-t)<=1e-6)
    tr=np.loadtxt(d/'hf_local.tum');assert len(tr)>10000 and np.isfinite(tr).all() and np.all(np.diff(tr[:,0])>0)
    buf=[];dt=[]
    for line in (d/'hf.log').open(errors='replace'):
        if 'HF_DIAG_FACTOR,' in line:
            name,t,status,key,ds=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
            assert name=='LioAbsolute' and status=='buffered' and abs(float(ds))<=.0250001
            buf.append(round(float(t)*1e6));dt.append(abs(float(ds)))
    assert len(buf)==len(set(buf))==s['lio_submitted'] and len(buf)>.98*len(lio) and s['lio_pending_at_shutdown']==0
    # Export a bootstrap gauge witness to help later in-process binding design.
    # No map pose/evaluator entered this no-map H process. The witness is NOT
    # a runtime certificate for another execution.
    boot=prov['bootstrap_ns']*1e-9;k=int(np.argmin(abs(tr[:,0]-boot)));w=tr[k]
    write(p/'report.json',dict(stage='Map-1-C2-B3-H',passed=True,gnss_off=True,map_off=True,recorded_lio=True,same_run_live_frontend=False,
        imu_callbacks=len(q[IMU]['header_ns']),lio_callbacks=len(lio),lio_factors=len(buf),max_graph_association_s=max(dt),
        hf_samples=len(tr),bootstrap_witness=dict(requested_stamp_ns=prov['bootstrap_ns'],actual_state_stamp_s=float(w[0]),nearest_difference_ms=float(abs(w[0]-boot)*1e3),
        T_world_imu_xyz_xyzw=w[1:].tolist(),requires_same_run_in_process_binding=True),source_binding_qualified=False,formal_accuracy_admission=False,promotion=False))
    print((p/'report.json').read_text())
if __name__=='__main__':
    cmd=sys.argv[1];args=list(map(Path,sys.argv[2:]))
    if cmd=='prepare':prepare(*args)
    elif cmd=='replay':replay(*args)
    elif cmd=='audit':audit(*args)
    else:raise ValueError(cmd)
