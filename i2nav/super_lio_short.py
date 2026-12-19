#!/usr/bin/env python3
"""Short or full pure-LIO replay; read ground truth only after playback."""
import collections
import json
import os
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
MODE=os.environ.get('I2NAV_MODE','short')
assert MODE in ('short','full')
RATE=float(os.environ.get('I2NAV_RATE','1'))
assert 0<RATE<=4
TOTAL_DURATION=(meta['end_ns']-BASE)/1e9
DURATION=120.0 if MODE=='short' else TOTAL_DURATION
IMU=contract['imu_topic']
LIDAR=contract['lidar_topic']

def save(name,value):
    # Numpy scalar booleans and numbers must be converted to native JSON types.
    def encode(x):
        if isinstance(x,np.generic): return x.item()
        raise TypeError(f'Unsupported JSON type: {type(x).__name__}')
    (out/name).write_text(json.dumps(value,indent=2,allow_nan=False,default=encode)+'\n')
    print(name,json.dumps(value,allow_nan=False,default=encode),flush=True)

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
if MODE=='full': DURATION=TOTAL_DURATION-offset
expected_imu=int(np.count_nonzero((a[:,0]>=offset)&(a[:,0]<offset+DURATION)))
assert expected_imu>0.95*200*DURATION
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
        player=subprocess.Popen(['ros2','bag','play',bag,'--start-offset',str(offset),'--playback-duration',str(DURATION),'--rate',str(RATE),'--clock','--delay','3','--disable-keyboard-controls','--topics',LIDAR,IMU],stdout=plog,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+DURATION/RATE+90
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
run={'player_exit_code':player_rc,'lio_exit_code_after_stop':lio_rc,'lio_alive_until_drain':lio_alive,'timed_out':timed_out,'received':dict(received),'expected_imu':expected_imu,'collector_imu_delivery_ratio':received['imu']/expected_imu,'invalid_output_count':len(invalid),'invalid_examples':invalid[:10],'static_candidate':chosen,'offset_s':offset,'duration_s':DURATION,'mode':MODE,'playback_rate':RATE,'trajectory_rows':len(traj)}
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
    # Fixed scale alignment: fit on all matches and, separately, the first 30 s.
    # The first-window fit is frozen for later error calculations to expose drift.
    def align(x,y,yaw_only=False,fit=None):
        if fit is None: fit=np.ones(len(x),dtype=bool)
        a=x[fit].mean(axis=0); b=y[fit].mean(axis=0)
        X=x[fit]-a; Y=y[fit]-b
        d=2 if yaw_only else 3
        u,_,vt=np.linalg.svd(X[:,:d].T@Y[:,:d])
        s=np.eye(d); s[-1,-1]=np.linalg.det(u@vt)
        R=np.eye(3); R[:d,:d]=u@s@vt
        tr=b-a@R
        aligned=x@R+tr
        e=aligned-y
        def metrics(e):
            return {'rmse_m':float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),'horizontal_rmse_m':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2))),'max_3d_error_m':float(np.linalg.norm(e,axis=1).max()),'final_error_m':float(np.linalg.norm(e[-1]))}
        val=metrics(e)
        val.update({'fit_count':int(fit.sum()),'rotation_row_convention':R.tolist(),'translation_m':tr.tolist(),'alignment_tilt_deg':float(np.rad2deg(np.arccos(np.clip(R[2,2],-1,1))))})
        if (~fit).any(): val['post_fit']=metrics(e[~fit])
        return val,aligned,e
    se3,a3,e3=align(x,y)
    yaw,ay,ey=align(x,y,True)
    fit=t<=t[0]+30
    early={}
    early_yaw=ay; early_err=ey
    if fit.sum()>=30 and np.linalg.norm(np.ptp(y[fit],axis=0))>2:
        early['se3'],_,_=align(x,y,False,fit)
        early['yaw_translation'],early_yaw,early_err=align(x,y,True,fit)
    # Relative displacement error over fixed time horizons using one frozen yaw transform.
    horizons={}
    for dt in (10,60,120):
        ok=t+dt<=t[-1]
        if ok.sum()<10: continue
        p2=np.column_stack([np.interp(t[ok]+dt,t,early_yaw[:,i]) for i in range(3)])
        y2=np.column_stack([np.interp(t[ok]+dt,t,y[:,i]) for i in range(3)])
        e=(p2-early_yaw[ok])-(y2-y[ok])
        horizons[str(dt)]={'pairs':int(ok.sum()),'translation_rmse_m':float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2)))}
    np.savetxt(out/'trajectory_comparison.csv',np.column_stack((t,t-t[0],y,a3,ay,early_yaw,e3,ey,early_err)),delimiter=',',header='unix_s,relative_s,truth_e,truth_n,truth_u,se3_e,se3_n,se3_u,yaw_e,yaw_n,yaw_u,early_yaw_e,early_yaw_n,early_yaw_u,se3_err_e,se3_err_n,se3_err_u,yaw_err_e,yaw_err_n,yaw_err_u,early_yaw_err_e,early_yaw_err_n,early_yaw_err_u',comments='',fmt='%.9f')
    save('accuracy.json',{'association_count':len(x),'truth_overlap_s':float(t[-1]-t[0]),'truth_distance_m':float(np.linalg.norm(np.diff(y,axis=0),axis=1).sum()),'se3':se3,'yaw_translation':yaw,'initial_30s_fit':early,'relative_displacement_error':horizons,'relative_displacement_alignment':'initial 30-second yaw fit when observable, otherwise global yaw fit','alignment':'evaluation only; fixed scale; no truth input to Super-LIO','status':MODE+' diagnostic'})
else:
    save('accuracy.json',{'association_count':len(x),'status':'insufficient overlap'})
# Explicitly cast every gate to bool before JSON persistence.
expected_overlap=max(0.,min((BASE/1e9)+offset+DURATION,truth[-1,0])-max((BASE/1e9)+offset,truth[0,0]))
min_odom=900 if MODE=='short' else int(.95*10*DURATION)
min_truth=600 if MODE=='short' else int(.90*10*expected_overlap)
gate={k:bool(v) for k,v in {'player_ok':player_rc==0 and not timed_out,'lio_survived':lio_alive,'finite_monotonic':not invalid,'odom_count':len(traj)>=min_odom,'odom_duration':len(traj)>1 and traj[-1,0]-traj[0,0]>=DURATION-15,'truth_overlap':len(x)>=min_truth,'collector_imu_delivery_ge_98pct':received['imu']>=.98*expected_imu,'static_candidate':chosen['static_candidate']}.items()}
save('gates.json',gate)
save('gate_thresholds.json',{'minimum_odometry_count':min_odom,'minimum_truth_matches':min_truth,'minimum_output_duration_s':DURATION-15,'expected_truth_overlap_s':expected_overlap,'imu_delivery_ratio':0.98,'mode':MODE,'playback_rate':RATE})
assert all(gate.values()),gate
