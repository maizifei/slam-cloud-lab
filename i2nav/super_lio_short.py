#!/usr/bin/env python3
"""Measure short pure-LIO execution; ground truth is read only after replay."""
import collections
import json
import pathlib
import subprocess
import signal
import time
import numpy as np
import yaml
import rclpy
import rosbag2_py
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message

bag='i2nav_ready/bag'
out=pathlib.Path('evidence07')
out.mkdir(exist_ok=True)
contract=json.loads(pathlib.Path('i2nav_ready/contract.json').read_text())
meta=json.loads(pathlib.Path('i2nav_ready/conversion.json').read_text())
BASE=meta['start_ns']
DURATION=120.0
IMU=contract['imu_topic']
LIDAR=contract['lidar_topic']

def save(name,value):
    (out/name).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
    print(name,json.dumps(value),flush=True)

def ns(m): return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def vec(v): return [v.x,v.y,v.z]
def norm_q(q): return np.linalg.norm(q,axis=-1)
def stats(v):
    v=np.asarray(v,dtype=float)
    return {k:float(x) for k,x in zip(['min','median','p95','max'],np.percentile(v,[0,50,95,100]))}
def stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try: p.wait(20)
        except subprocess.TimeoutExpired:
            p.kill(); p.wait()
    return p.returncode

# Sensor-only initialization assessment. No truth is used to choose a window.
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag,storage_id='sqlite3'),
            rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=[IMU]))
imu=[]
while reader.has_next():
    topic,raw,t=reader.read_next()
    rel=(t-BASE)/1e9
    if rel>30+DURATION+2: break
    m=deserialize_message(raw,Imu)
    imu.append([rel,*vec(m.linear_acceleration),*vec(m.angular_velocity)])
del reader
a=np.array(imu); assert len(a)>5000 and np.isfinite(a).all()
windows=[]
for start in range(30):
    x=a[(a[:,0]>=start)&(a[:,0]<start+2)]
    if len(x)<350: continue
    gyro=float(np.sqrt(np.mean(np.sum(x[:,4:7]**2,axis=1))))
    acc_std=float(np.linalg.norm(np.std(x[:,1:4],axis=0)))
    grav=float(np.linalg.norm(np.mean(x[:,1:4],axis=0)))
    static=gyro<=.05 and acc_std<=.25 and 9.0<=grav<=10.6
    windows.append({'start_s':start,'count':len(x),'gyro_rms_radps':gyro,'acc_vector_std_mps2':acc_std,'mean_acc_norm_mps2':grav,'static_candidate':static,'score':gyro/.05+acc_std/.25})
assert windows
chosen=next((w for w in windows if w['static_candidate']),min(windows,key=lambda x:x['score']))
offset=float(chosen['start_s'])
expected_imu=int(np.count_nonzero((a[:,0]>=offset)&(a[:,0]<offset+DURATION)))
assert expected_imu>23000
save('initialization.json',{'selected':chosen,'windows':windows,'stationary_gate':'gyro rms<=0.05 rad/s; accel vector std<=0.25 m/s2; mean norm 9.0..10.6. Engineering pre-screen; not proof of zero velocity.','truth_used':False})
params=yaml.safe_load(pathlib.Path('lio_ws/src/upstream/src/super_lio/config/livox_360.yaml').read_text())
p=params['/**']['ros__parameters']
p['lio.ros.imu_topic']=IMU; p['lio.ros.lidar_topic']=LIDAR
T=np.asarray(contract['T_I_L'])
p['lio.extrinsic.lidar_imu']=[float(x) for x in np.r_[T[:3,3],T[:3,:3].T.reshape(-1)]]
for k in ('lio.output.map','lio.output.dense','lio.output.plan_env_world','lio.output.plan_env_body','lio.output.ml_map','lio.output.planner'):
    p[k]=False
p['lio.map.save_map']=False
p['lio.output.robot']=False
p['lio.eva.timer']=True
(out/'super_lio.yaml').write_text(yaml.safe_dump(params,sort_keys=False))

rclpy.init()
node=Node('i2nav_lio_benchmark_collector')
rows=[]; invalid=[]; received=collections.Counter()
def odom_callback(msg):
    q=msg.pose.pose.orientation
    v=[ns(msg)/1e9,*vec(msg.pose.pose.position),q.x,q.y,q.z,q.w]
    if not np.isfinite(v).all() or abs(np.linalg.norm(v[4:])-1)>1e-3:
        invalid.append('nonfinite pose or invalid quaternion')
        return
    if rows and v[0]<=rows[-1][0]:
        invalid.append('nonmonotonic odom timestamp')
        return
    rows.append(v)
    received['odom']+=1
def imu_callback(msg): received['imu']+=1
sub=node.create_subscription(Odometry,'/lio/odom',odom_callback,qos_profile_sensor_data)
imu_sub=node.create_subscription(Imu,IMU,imu_callback,qos_profile_sensor_data)
prefix=subprocess.check_output(['ros2','pkg','prefix','super_lio'],text=True).strip()
binary=str(pathlib.Path(prefix)/'lib/super_lio/super_lio_node')
player_rc=None; lio_rc=None; lio_alive=False; timed_out=False
with (out/'lio.log').open('w') as llog, (out/'player.log').open('w') as plog:
    lio=subprocess.Popen([binary,'--ros-args','--params-file',str(out/'super_lio.yaml'),'-p','use_sim_time:=true'],stdout=llog,stderr=subprocess.STDOUT)
    player=None
    try:
        deadline=time.monotonic()+8
        while time.monotonic()<deadline:
            assert lio.poll() is None,'LIO startup failed'
            rclpy.spin_once(node,timeout_sec=.1)
            if node.count_publishers('/lio/odom')>0 and node.count_subscribers(LIDAR)>=1 and node.count_subscribers(IMU)>=2:
                break
        player=subprocess.Popen(['ros2','bag','play',bag,'--start-offset',str(offset),'--playback-duration',str(DURATION),'--rate','1','--clock','--delay','3','--disable-keyboard-controls','--topics',LIDAR,IMU],stdout=plog,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+DURATION+90
        while player.poll() is None and time.monotonic()<deadline and lio.poll() is None:
            rclpy.spin_once(node,timeout_sec=.025)
        timed_out=player.poll() is None and time.monotonic()>=deadline
        if player.poll() is None: stop(player)
        player_rc=player.returncode
        if lio.poll() is None:
            drain=time.monotonic()+10
            while time.monotonic()<drain: rclpy.spin_once(node,timeout_sec=.05)
        lio_alive=lio.poll() is None
    finally:
        if player is not None and player.poll() is None: stop(player)
        lio_rc=stop(lio)
        node.destroy_node(); rclpy.shutdown()
traj=np.asarray(rows,dtype=float).reshape(-1,8)
np.savetxt(out/'lio_local.tum',traj,fmt=['%.9f']*8)
run={'player_exit_code':player_rc,'lio_exit_code_after_stop':lio_rc,'lio_alive_until_drain':lio_alive,'timed_out':timed_out,'received':dict(received),'expected_imu':expected_imu,'collector_imu_delivery_ratio':received['imu']/expected_imu,'invalid_output_count':len(invalid),'invalid_examples':invalid[:10],'static_candidate':chosen,'offset_s':offset,'duration_s':DURATION,'trajectory_rows':len(traj)}
if len(traj)>1:
    run.update({'output_duration_s':float(traj[-1,0]-traj[0,0]),'output_dt_s':stats(np.diff(traj[:,0])),'distance_m':float(np.linalg.norm(np.diff(traj[:,1:4],axis=0),axis=1).sum()),'output_unix_first':float(traj[0,0]),'output_unix_last':float(traj[-1,0])})
save('run.json',run)

# Only here read ground truth: after the process has been stopped.
truth=np.loadtxt('i2nav_ready/truth_mid360_enu_flu.tum')
valid=(traj[:,0]>=truth[0,0])&(traj[:,0]<=truth[-1,0])
x=traj[valid,1:4]
if len(x)>=20:
    t=traj[valid,0]
    y=np.column_stack([np.interp(t,truth[:,0],truth[:,i]) for i in range(1,4)])
    # Both fixed scale SE(3) and yaw+translation metrics. No estimator feedback.
    def align(x,y,yaw_only=False):
        X=x-x.mean(axis=0); Y=y-y.mean(axis=0)
        d=2 if yaw_only else 3
        u,_,vt=np.linalg.svd(X[:,:d].T@Y[:,:d])
        s=np.eye(d); s[-1,-1]=np.linalg.det(u@vt)
        R=np.eye(3); R[:d,:d]=u@s@vt
        aligned=X@R+y.mean(axis=0)
        e=aligned-y
        return {'rmse_m':float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),'horizontal_rmse_m':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2))),'max_3d_error_m':float(np.linalg.norm(e,axis=1).max()),'final_error_m':float(np.linalg.norm(e[-1])),'rotation_row_convention':R.tolist(),'translation_m':(y.mean(axis=0)-x.mean(axis=0)@R).tolist()}
    save('accuracy.json',{'association_count':len(x),'truth_overlap_s':float(t[-1]-t[0]),'se3':align(x,y),'yaw_translation':align(x,y,True),'alignment':'evaluation only; fixed scale; no truth input to Super-LIO','status':'short diagnostic, not full sequence baseline'})
else:
    save('accuracy.json',{'association_count':len(x),'status':'insufficient overlap'})
gate={'player_ok':player_rc==0 and not timed_out,'lio_survived':lio_alive,'finite_monotonic':not invalid,'odom_count':len(traj)>=900,'odom_duration':len(traj)>1 and traj[-1,0]-traj[0,0]>=105,'truth_overlap':len(x)>=600,'collector_imu_delivery_ge_98pct':received['imu']>=.98*expected_imu,'static_candidate':chosen['static_candidate']}
save('gates.json',gate)
assert all(v for k,v in gate.items() if k!='static_candidate'),gate
print('Static initialization status:',chosen['static_candidate'],'(if false, treat results as diagnostic only)',flush=True)
