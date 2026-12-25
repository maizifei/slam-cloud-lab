import pathlib,json,sqlite3,sys,subprocess,signal,time,os
import yaml,numpy as np
import rclpy
from rclpy.serialization import serialize_message,deserialize_message
from sensor_msgs.msg import Imu,NavSatFix
from nav_msgs.msg import Odometry
import rosbag2_py as rb
from reference_audit import exact_ns
P=pathlib.Path
out=P('f2a2');out.mkdir(exist_ok=True)
seq='ugv_transition00'
gnss=next(P('input').rglob(seq+'-right.json'))
rows=json.loads(gnss.read_text())
traj=next(P('prior').rglob('max_end/trajectory.tum'))
db=next(P('c6-view/sensors').rglob('*.db3'))
con=sqlite3.connect(str(db))
imu='/os_cloud_node/imu/data_raw'
tid=con.execute('select id from topics where name=?',(imu,)).fetchone()[0]
start=con.execute('select min(timestamp) from messages where topic_id=?',(tid,)).fetchone()[0];duration=int(os.environ.get('FPV2_DURATION','120'));end=start+duration*10**9
events=[]
for t,b in con.execute('select timestamp,data from messages where topic_id=? and timestamp>=? and timestamp<? order by timestamp',(tid,start,end)):
    events.append((t,imu,b))
def stamp(m,t):m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9
for line in traj.read_text().splitlines():
    if not line.strip() or line.startswith('#'):continue
    a=line.split();t=exact_ns(a[0])
    if not start<=t<end:continue
    m=Odometry();stamp(m,t);m.header.frame_id='lio_world';m.child_frame_id='imu'
    p=m.pose.pose.position;q=m.pose.pose.orientation
    p.x,p.y,p.z=map(float,a[1:4]);q.x,q.y,q.z,q.w=map(float,a[4:8])
    events.append((t,'/lio/odom',serialize_message(m)))
for a in rows:
    t=a['stamp_ns']
    if not start<=t<end:continue
    m=NavSatFix();stamp(m,t);m.header.frame_id='gnss_antenna';m.status.status=0
    m.latitude=a['latitude_deg'];m.longitude=a['longitude_deg'];m.altitude=a['altitude_m'];m.position_covariance=np.array(a['covariance_enu_m2']).reshape(-1).tolist();m.position_covariance_type=3
    events.append((t,'/rtk/fixed',serialize_message(m)))
from collections import Counter
counts=Counter(x[1] for x in events);assert counts[imu]>duration*90 and counts['/lio/odom']>duration*8,counts
if duration==120: assert counts['/rtk/fixed']>100,counts
w=rb.SequentialWriter();w.open(rb.StorageOptions(uri='f2a2-bag',storage_id='sqlite3'),rb.ConverterOptions('cdr','cdr'))
for name,typ in [(imu,'sensor_msgs/msg/Imu'),('/lio/odom','nav_msgs/msg/Odometry'),('/rtk/fixed','sensor_msgs/msg/NavSatFix')]:
    w.create_topic(rb.TopicMetadata(id=0,name=name,type=typ,serialization_format='cdr'))
for t,n,b in sorted(events,key=lambda x:x[0]):w.write(n,b,t)
del w,events
lock=json.loads(P('v2/data/fpv2/c6-extrinsics-lock.json').read_text())
core=yaml.safe_load(P('config/rtk_slam/hf_core.yaml').read_text());core['/rtk_hf_estimator']['ros__parameters']['sensor_params'].update(imuRate=100.0,createStateEveryNthImuMeasurement=int(os.environ.get('FPV2_STATE_STRIDE','4')))
(out/'core.yaml').write_text(yaml.safe_dump(core))
results={}
for arm,lever,use in [('B',[0.,0.,0.],False),('C1',[0.,0.,0.],True),('C2',lock['gnss_candidate']['right'],True)]:
    if os.environ.get('FPV2_LOCAL_ONLY')=='1' and use: continue
    if arm not in os.environ.get('FPV2_ARMS','B,C1,C2').split(','): continue
    d=(out/arm).resolve();d.mkdir()
    trace=d/'r2r2-trace';trace.mkdir()
    cfg=yaml.safe_load(P('config/rtk_slam/experiment.yaml').read_text());cfg['frames'].update(t_imu_antenna_m=lever,t_imu_base_m=[0.,0.,0.]);cfg['gnss']['rate_hz']=2.;cfg['initialize'].update(max_pair_time_difference_s=.06,max_horizontal_fit_rmse_m=.6,max_subwindow_yaw_difference_deg=12.)
    (d/'experiment.yaml').write_text(yaml.safe_dump(cfg))
    subprocess.run(['python3','scripts/render_params.py',str(d/'experiment.yaml'),str(d/'params.yaml'),str(d),'baseline'],check=True)
    params=yaml.safe_load((d/'params.yaml').read_text())
    node=next(iter(params.values()))['ros__parameters']
    node.setdefault('adapter',{})['factor_delay_s']=float(os.environ.get('FPV2_FACTOR_DELAY','0'))
    (d/'params.yaml').write_text(yaml.safe_dump(params))
    with (d/'hf.log').open('w') as h,(d/'player.log').open('w') as l:
        p=subprocess.Popen(['ros2','run','rtk_hf_adapter','rtk_hf_estimator','--ros-args','--params-file',str(out/'core.yaml'),'--params-file',str(d/'params.yaml'),'-p','use_sim_time:=true','-r','/imu_topic:='+imu],stdout=h,stderr=subprocess.STDOUT,env={**os.environ,'HF_E2CR2_IMU_TRACE':str(d/'imu-receipt.txt'),'HF_E2CR2R2_TRACE_DIR':str(trace)},start_new_session=True)
        try:
            time.sleep(8)
            assert p.poll() is None
            topics=[imu,'/lio/odom']+(['/rtk/fixed'] if use else [])
            x=subprocess.Popen(['ros2','bag','play','f2a2-bag','--clock','--rate','1.0','--delay','3','--disable-keyboard-controls','--topics',*topics],stdout=l,stderr=subprocess.STDOUT,start_new_session=True)
            deadline=time.monotonic()+duration+60
            while x.poll() is None and p.poll() is None and time.monotonic()<deadline: time.sleep(.2)
            if x.poll() is None: os.killpg(x.pid,signal.SIGINT);x.wait(timeout=15)
            time.sleep(2);live=p.poll() is None
            if not live: print((d/'hf.log').read_text()[-12000:],flush=True)
        finally:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(30)
                except subprocess.TimeoutExpired:p.kill();p.wait()
    summary=json.loads((d/'adapter_summary.json').read_text()) if (d/'adapter_summary.json').exists() else {}
    stats={}
    for n in ('lio_local.tum','hf_local.tum','traj_online.txt'):
        f=d/n;stats[n]=len(f.read_text().splitlines()) if f.exists() else 0
    results[arm]=dict(summary=summary,imu_receipt_rows=len((d/'imu-receipt.txt').read_text().splitlines()) if (d/'imu-receipt.txt').exists() else 0,rows=stats,player_exit=x.returncode,live=live,exit=p.returncode,pass_runtime=bool(live and x.returncode==0 and stats['hf_local.tum']>100 and summary.get('lio_submitted',0)>duration*7.5 and (not use or (summary.get('heading_locked') and summary.get('gnss_submitted',0)>20))))
    assoc=[line.split('HF_E2BR_ASSOC,',1)[1].split(',') for line in (d/'hf.log').read_text(errors='replace').splitlines() if 'HF_E2BR_ASSOC,LioAbsolute,' in line]
    accepted=sum(len(a)==6 and a[-1].strip()=='1' for a in assoc)
    results[arm]['lio_association']={'attempts':len(assoc),'accepted':accepted,'rate':accepted/max(1,len(assoc))}
    results[arm]['association_gate']=bool(len(assoc)>duration*7.5 and accepted/max(1,len(assoc))>=.95)
    (out/'qualification.json').write_text(json.dumps(dict(counts=counts,arms=results,recorded_lio=True,formal_admission=False),indent=2));print(json.dumps(results[arm]),flush=True)
assert results and all(a['pass_runtime'] for a in results.values()),results
