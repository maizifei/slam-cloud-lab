"""Sensor-only Super-LIO smoke replay, using pinned ROS2 interfaces."""
import sys,time,json,subprocess,signal
from pathlib import Path
import numpy as np,yaml,rclpy,rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu,PointCloud2,NavSatFix
from livox_ros_driver2.msg import CustomMsg,CustomPoint
from nav_msgs.msg import Odometry
bag=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(exist_ok=True)
params=yaml.safe_load(Path('ws/src/super-lio/src/super_lio/config/livox_360.yaml').read_text())
p=params['/**']['ros__parameters']
from contract_loader import super_lio
generated=super_lio(Path(__file__).resolve().parent)
cal=json.loads((bag.parent/'calibration.json').read_text())
T=np.asarray(cal['lidar_imu_transform']).reshape(4,4)
assert cal['imu_acceleration_unit']=='m/s^2' and cal['gnss_lever_arm_m'] is None
generated['lio.extrinsic.lidar_imu']=T[:3,3].tolist()+T[:3,:3].flatten(order='F').tolist()
generated['lio.extrinsic.lidar_imu']=[float(x) for x in generated['lio.extrinsic.lidar_imu']]
p.update(generated)
p.update({'lio.map.save_map':False,'lio.output.robot':False,'lio.eva.timer':True})
for k in ('map','dense','plan_env_world','plan_env_body','ml_map','planner'): p['lio.output.'+k]=False
(out/'params.yaml').write_text(yaml.safe_dump(params))
import os
cfg=yaml.safe_load(Path('config/rtk_slam/experiment.yaml').read_text())
cfg['frames']['t_imu_antenna_m']=[0.,0.,0.]
cfg['frames']['t_imu_base_m']=[0.,0.,0.]
cfg['initialize'].update(minimum_fixed_samples=20,minimum_horizontal_span_m=30.,max_horizontal_fit_rmse_m=20.,max_subwindow_yaw_difference_deg=15.,max_pair_time_difference_s=.08)
cfg['gnss'].update(rate_hz=1.,min_sigma_enu_m=[.1,.1,.3],fallback_sigma_enu_m=[10.,10.,20.],recovery_consecutive_fixes=1)
(out/'experiment.yaml').write_text(yaml.safe_dump(cfg))
subprocess.run(['python3','scripts/render_params.py',str(out/'experiment.yaml'),str(out/'adapter.yaml'),str(out.resolve()),'baseline'],check=True)
rclpy.init();node=rclpy.create_node('mag4d_smoke')
ip=node.create_publisher(Imu,'/livox/imu',qos_profile_sensor_data)
lp=node.create_publisher(CustomMsg,'/mag4d/custom',qos_profile_sensor_data)
gp=node.create_publisher(NavSatFix,'/ublox_gps_node/fix',qos_profile_sensor_data)
rows=[];gnss=0
def cb(m):
    q=m.pose.pose.orientation;v=m.pose.pose.position
    rows.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,v.x,v.y,v.z,q.x,q.y,q.z,q.w])
sub=node.create_subscription(Odometry,'/lio/odom',cb,qos_profile_sensor_data)
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
base=None;start=None;scans=0;imu=0;skipped=0;clipped=0
with (out/'lio.log').open('w') as log,(out/'hf.log').open('w') as hlog:
    hf=subprocess.Popen(['ros2','run','rtk_hf_adapter','rtk_hf_estimator','--ros-args','--params-file','config/rtk_slam/hf_core.yaml','--params-file',str(out/'adapter.yaml'),'-r','/imu_topic:=/livox/imu','-r','/rtk/fixed:=/ublox_gps_node/fix'],stdout=hlog,stderr=subprocess.STDOUT,start_new_session=True)
    proc=subprocess.Popen(['ros2','run','super_lio','super_lio_node','--ros-args','--params-file',str(out/'params.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline=time.monotonic()+30
        while time.monotonic()<deadline and (lp.get_subscription_count()==0 or ip.get_subscription_count()<2 or gp.get_subscription_count()==0):
            assert proc.poll() is None, (out/'lio.log').read_text()[-4000:]
            rclpy.spin_once(node,timeout_sec=.1)
        assert lp.get_subscription_count()>0 and ip.get_subscription_count()>=2 and gp.get_subscription_count()>0
        while reader.has_next():
            topic,raw,t=reader.read_next()
            if base is None: base=t;start=time.monotonic()
            if t-base>=float(sys.argv[3])*10**9: break
            assert proc.poll() is None and hf.poll() is None
            if topic=='/livox/imu':
                m=deserialize_message(raw,Imu);pub=ip;imu+=1
            elif topic=='/ublox_gps_node/fix':
                m=deserialize_message(raw,NavSatFix);pub=gp;gnss+=1
            else:
                assert topic=='/livox/lidar'
                if skipped==0: skipped+=1;continue
                pc=deserialize_message(raw,PointCloud2)
                dt=np.dtype({'names':['x','y','z','intensity','tag','line','timestamp'],'formats':['<f4']*4+['u1','u1','<f8'],'offsets':[0,4,8,12,16,17,18],'itemsize':26})
                assert pc.point_step==26 and pc.height==1 and not pc.is_bigendian
                a=np.frombuffer(pc.data,dtype=dt,count=pc.width)
                a=a[np.argsort(a['timestamp'],kind='stable')]
                h=pc.header.stamp.sec*10**9+pc.header.stamp.nanosec
                offsets=a['timestamp'].astype(np.int64)-h
                assert offsets.min()>=-256 and offsets.max()<110000000
                clipped+=int(np.count_nonzero((a['intensity']<0)|(a['intensity']>255)))
                m=CustomMsg();m.header=pc.header;m.timebase=h;m.point_num=len(a)
                m.points=[CustomPoint(offset_time=int(max(0,o)),x=float(v['x']),y=float(v['y']),z=float(v['z']),reflectivity=int(np.clip(v['intensity'],0,255)),tag=int(v['tag']),line=int(v['line'])) for v,o in zip(a,offsets)]
                pub=lp;scans+=1
            while time.monotonic()<start+(t-base)*1e-9:
                rclpy.spin_once(node,timeout_sec=.001)
            pub.publish(m);rclpy.spin_once(node,timeout_sec=0)
        deadline=time.monotonic()+8
        while time.monotonic()<deadline and proc.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
        alive=proc.poll() is None and hf.poll() is None
    finally:
        if proc.poll() is None:
            import os
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        if hf.poll() is None:
            os.killpg(hf.pid,signal.SIGINT)
            try:hf.wait(30)
            except subprocess.TimeoutExpired:os.killpg(hf.pid,signal.SIGKILL);hf.wait()
        node.destroy_node();rclpy.shutdown()
a=np.asarray(rows).reshape(-1,8)
result=dict(scans=scans,imu=imu,skipped_first=skipped,intensity_clipped=clipped,odom=len(a),alive=alive,finite=bool(np.isfinite(a).all()),monotonic=bool((np.diff(a[:,0])>0).all()),duration_s=float(a[-1,0]-a[0,0]) if len(a)>1 else 0,pose_frame='imu',promotion=False)
(out/'smoke.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
summary=json.loads((out/'adapter_summary.json').read_text())
def stats(name):
    p=out/name
    if not p.exists() or not p.stat().st_size:return dict(rows=0,span=0,finite=True,monotonic=True)
    a=np.loadtxt(p,ndmin=2);d=np.diff(a[:,0])
    return dict(rows=len(a),span=float(a[-1,0]-a[0,0]),finite=bool(np.isfinite(a).all()),monotonic=bool((d>0).all()),max_gap=float(d.max()) if len(d) else None)
local=stats('hf_local.tum');glob=stats('traj_online.txt')
result.update(gnss=gnss,hf=summary,local=local,global_stats=glob,reference_used=False,zero_lever_arm_assumed=True)
mode=sys.argv[4]
expected={'campus':(12039,240805,1204),'circle':(7631,152603,1288)}[mode]
gates=dict(alive=alive,lio=len(a)>=.95*expected[0],imu=imu==expected[1],gnss=gnss==expected[2],local=local['span']>=float(sys.argv[3])-20,finite=local['finite'] and glob['finite'],monotonic=local['monotonic'] and glob['monotonic'],local_gap=local['max_gap'] is not None and local['max_gap']<1)
if mode=='campus':
    gates.update(heading=summary['heading_locked'],factors=summary['gnss_submitted']>=500,global_span=glob['span']>=900)
else:
    gates.update(no_false_lock=not summary['heading_locked'],no_global=glob['rows']==0,no_gnss_factors=summary['gnss_submitted']==0)
result['gates']=gates
result['mode']=mode
(out/'fusion-result.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
np.save(out/'estimate.npy',a)
assert all(gates.values()),gates
