#!/usr/bin/env python3
"""Generate one native LIO tape per scene; no HF/GNSS/reference enters frontend."""
import collections, json, os, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
import yaml
import rclpy, rosbag2_py as rb
from rclpy.serialization import deserialize_message,serialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu,PointCloud2,NavSatFix
from nav_msgs.msg import Odometry
from livox_ros_driver2.msg import CustomMsg,CustomPoint
from receipt_trace import audit as audit_trace
HERE=Path(__file__).resolve().parent
scene,view,out,config=sys.argv[1:];view,out,config=map(Path,(view,out,config))
case=json.loads((HERE/'cases.json').read_text())['cases'][scene]
out=out.resolve();out.mkdir(exist_ok=True)
# The frozen P2-C2 Super-LIO patch requires HF_E2CR2R2_TRACE_DIR in both handlers.
# Fail early instead of aborting on the first dispatched message.
assert os.access(out,os.W_OK|os.X_OK)
trace_env=dict(os.environ,HF_E2CR2R2_TRACE_DIR=str(out),HF_GRAVITY_MODE='baseline')
for f in ('lio_imu_received_ns.txt','lio_lidar_received_ns.txt'):
 assert not (out/f).exists(), 'stale native trace'
exe=Path(subprocess.check_output(['ros2','pkg','prefix','super_lio'],text=True).strip())/'lib/super_lio/super_lio_node'
assert exe.is_file() and os.access(exe,os.X_OK)

def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
p=yaml.safe_load(config.read_text());v=p['/**']['ros__parameters']
T=np.asarray(json.loads((view/'calibration.json').read_text())['lidar_imu_transform']).reshape(4,4)
v.update({'lio.ros.lidar_topic':'/mag4d/custom','lio.ros.imu_topic':'/livox/imu','lio.sensor.lidar_type':1,'lio.sensor.imu_type':0,'lio.extrinsic.lidar_imu':T[:3,3].tolist()+T[:3,:3].flatten(order='F').tolist(),'lio.map.save_map':False,'lio.output.robot':False,'lio.eva.timer':True})
for k in ('map','dense','plan_env_world','plan_env_body','ml_map','planner'):v['lio.output.'+k]=False
(out/'lio.yaml').write_text(yaml.safe_dump(p))
IMU='/livox/imu';GNSS='/rtk/fixed';LIO='/lio/odom';topics={IMU:'sensor_msgs/msg/Imu',GNSS:'sensor_msgs/msg/NavSatFix',LIO:'nav_msgs/msg/Odometry'}
def writer(path, names):
 w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(path),storage_id='sqlite3'),rb.ConverterOptions('cdr','cdr'))
 for i,k in enumerate(names):w.create_topic(rb.TopicMetadata(id=i,name=k,type=topics[k],serialization_format='cdr'))
 return w
w=writer(out/'full',topics);n=writer(out/'no_gnss',(IMU,LIO))
latest=None;last_lio=0;seen=collections.Counter();rows=[];clip=0;lag=[]
sent={'imu':[],'lidar':[]};run_receipt=dict(ready=False,replay_completed=False,alive_before_shutdown=False,trace_dir=str(out),gravity_mode='baseline',executable=str(exe))
def record(topic,raw,ts):
 w.write(topic,raw,ts)
 if topic!=GNSS:n.write(topic,raw,ts)
def cb(m):
 global last_lio
 h=stamp(m);assert latest is not None and h>last_lio
 last_lio=h;pr=m.pose.pose.position;q=m.pose.pose.orientation
 rows.append([h*1e-9,pr.x,pr.y,pr.z,q.x,q.y,q.z,q.w])
 lag.append(max(0,latest-h))
 # Causal frontend receipt epoch in the recorded source clock. Never backdate.
 record(LIO,serialize_message(m),max(latest,h))
rclpy.init();node=rclpy.create_node('p2d2_native_lio')
ip=node.create_publisher(Imu,IMU,QoSProfile(depth=512,reliability=ReliabilityPolicy.RELIABLE))
lp=node.create_publisher(CustomMsg,'/mag4d/custom',QoSProfile(depth=20,reliability=ReliabilityPolicy.RELIABLE))
sub=node.create_subscription(Odometry,LIO,cb,qos_profile_sensor_data)
reader=rb.SequentialReader();reader.open(rb.StorageOptions(uri=str(view/'sensors'),storage_id='sqlite3'),rb.ConverterOptions('cdr','cdr'))
proc=None
with (out/'lio.log').open('w') as log:
 try:
  proc=subprocess.Popen([str(exe),'--ros-args','--params-file',str(out/'lio.yaml')],env=trace_env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  stable=None
  deadline=time.monotonic()+75
  while time.monotonic()<deadline:
   assert proc.poll() is None
   rclpy.spin_once(node,timeout_sec=.1)
   if ip.get_subscription_count()==1 and lp.get_subscription_count()==1 and node.count_publishers(LIO)==1:
    stable=stable or time.monotonic()
    if time.monotonic()-stable>=4:
     run_receipt['ready']=True;run_receipt['stable_seconds']=time.monotonic()-stable
     break
   else:stable=None
  else:raise RuntimeError('native LIO graph not ready')
  base=None
  while reader.has_next():
   topic,raw,t=reader.read_next();assert proc.poll() is None, f'Super-LIO exited {proc.returncode} at source counts {dict(seen)}'
   if base is None:base=t;start=time.monotonic()
   while time.monotonic()<start+(t-base)*1e-9:rclpy.spin_once(node,timeout_sec=.001)
   latest=t;seen[topic]+=1
   if topic==IMU:
    m=deserialize_message(raw,Imu);record(IMU,raw,t);ip.publish(m);sent['imu'].append(stamp(m))
   elif topic=='/ublox_gps_node/fix':record(GNSS,raw,t)
   else:
    assert topic=='/livox/lidar'
    if seen[topic]==1:continue # historical first-scan exclusion
    pc=deserialize_message(raw,PointCloud2)
    dt=np.dtype({'names':['x','y','z','intensity','tag','line','timestamp'],'formats':['<f4']*4+['u1','u1','<f8'],'offsets':[0,4,8,12,16,17,18],'itemsize':26})
    assert pc.point_step==26 and pc.height==1 and not pc.is_bigendian
    a=np.frombuffer(pc.data,dtype=dt,count=pc.width);a=a[np.argsort(a['timestamp'],kind='stable')]
    h=stamp(pc);off=a['timestamp'].astype(np.int64)-h
    assert off.min()>=-256 and off.max()<110000000
    clip+=int(np.count_nonzero((a['intensity']<0)|(a['intensity']>255)))
    m=CustomMsg();m.header=pc.header;m.timebase=h;m.point_num=len(a)
    m.points=[CustomPoint(offset_time=int(max(0,o)),x=float(v['x']),y=float(v['y']),z=float(v['z']),reflectivity=int(np.clip(v['intensity'],0,255)),tag=int(v['tag']),line=int(v['line'])) for v,o in zip(a,off)]
    lp.publish(m);sent['lidar'].append(h)
   rclpy.spin_once(node,timeout_sec=0)
  run_receipt['replay_completed']=True
  end=time.monotonic()+8
  while time.monotonic()<end:
   assert proc.poll() is None
   rclpy.spin_once(node,timeout_sec=.05)
  run_receipt['alive_before_shutdown']=proc.poll() is None
 finally:
  if proc and proc.poll() is None:
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(30)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
  run_receipt['process_exit']=None if proc is None else proc.returncode
  run_receipt['source_counts']=dict(seen);run_receipt['odom_count']=len(rows)
  run_receipt['native_callbacks']=audit_trace(out,sent)
  (out/'frontend-execution.json').write_text(json.dumps(run_receipt,indent=2))
  node.destroy_node();rclpy.shutdown()
del w,n
assert run_receipt['ready'] and run_receipt['replay_completed'] and run_receipt['alive_before_shutdown'] and run_receipt['process_exit']==0,run_receipt
assert all(v['exact'] for v in run_receipt['native_callbacks'].values()),run_receipt
assert len(sent['imu'])==case['counts'][IMU] and len(sent['lidar'])==case['counts']['/livox/lidar']-1
a=np.asarray(rows);assert dict(seen)==case['counts'] and len(a)>=.95*case['counts']['/livox/lidar'] and np.isfinite(a).all() and (np.diff(a[:,0])>0).all()
np.savetxt(out/'native_lio.tum',a,fmt='%.12f')
(out/'frontend.json').write_text(json.dumps(dict(source_counts=dict(seen),native_callbacks=run_receipt['native_callbacks'],process_exit=run_receipt['process_exit'],lio=len(a),first_scan_excluded=True,lio_span_s=float(np.ptp(a[:,0])),intensity_clipped=clip,receipt_lag_max_s=max(lag)*1e-9,reference_used=False,gnss_published=False,frontend_native=True),indent=2))
