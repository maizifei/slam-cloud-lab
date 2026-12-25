"""Sensor-only Super-LIO smoke replay, using pinned ROS2 interfaces."""
import sys,time,json,subprocess,signal
from pathlib import Path
import numpy as np,yaml,rclpy,rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu,PointCloud2
from livox_ros_driver2.msg import CustomMsg,CustomPoint
from nav_msgs.msg import Odometry
bag=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(exist_ok=True)
params=yaml.safe_load(Path('lio_ws/src/upstream/src/super_lio/config/livox_360.yaml').read_text())
p=params['/**']['ros__parameters']
from contract_loader import super_lio
generated=super_lio(Path(__file__).resolve().parent)
cal=json.loads((bag.parent/'calibration.json').read_text())
T=np.asarray(cal['lidar_imu_transform']).reshape(4,4)
assert cal['imu_acceleration_unit']=='m/s^2'
generated['lio.extrinsic.lidar_imu']=T[:3,3].tolist()+T[:3,:3].flatten(order='F').tolist()
p.update(generated)
p.update({'lio.map.save_map':False,'lio.output.robot':False,'lio.eva.timer':True})
for k in ('map','dense','plan_env_world','plan_env_body','ml_map','planner'): p['lio.output.'+k]=False
(out/'params.yaml').write_text(yaml.safe_dump(params))
rclpy.init();node=rclpy.create_node('mag4d_smoke')
ip=node.create_publisher(Imu,'/livox/imu',qos_profile_sensor_data)
lp=node.create_publisher(CustomMsg,'/mag4d/custom',qos_profile_sensor_data)
rows=[]
def cb(m):
    q=m.pose.pose.orientation;v=m.pose.pose.position
    rows.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,v.x,v.y,v.z,q.x,q.y,q.z,q.w])
sub=node.create_subscription(Odometry,'/lio/odom',cb,qos_profile_sensor_data)
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
base=None;start=None;scans=0;imu=0;skipped=0;clipped=0
with (out/'lio.log').open('w') as log:
    proc=subprocess.Popen(['ros2','run','super_lio','super_lio_node','--ros-args','--params-file',str(out/'params.yaml')],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        deadline=time.monotonic()+30
        while time.monotonic()<deadline and (lp.get_subscription_count()==0 or ip.get_subscription_count()==0):
            assert proc.poll() is None, (out/'lio.log').read_text()[-4000:]
            rclpy.spin_once(node,timeout_sec=.1)
        assert lp.get_subscription_count()>0 and ip.get_subscription_count()>0
        while reader.has_next():
            topic,raw,t=reader.read_next()
            if base is None: base=t;start=time.monotonic()
            if topic not in ('/livox/imu','/livox/lidar'): continue
            assert proc.poll() is None
            if topic=='/livox/imu':
                m=deserialize_message(raw,Imu);pub=ip;imu+=1
            else:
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
        alive=proc.poll() is None
    finally:
        if proc.poll() is None:
            import os
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        node.destroy_node();rclpy.shutdown()
a=np.asarray(rows).reshape(-1,8)
result=dict(scans=scans,imu=imu,skipped_first=skipped,intensity_clipped=clipped,odom=len(a),alive=alive,finite=bool(np.isfinite(a).all()),monotonic=bool((np.diff(a[:,0])>0).all()),duration_s=float(a[-1,0]-a[0,0]) if len(a)>1 else 0,pose_frame='imu',promotion=False)
(out/'smoke.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
np.save(out/'estimate.npy',a)
expected=int(sys.argv[3]); expected_imu=int(sys.argv[4])
assert alive and scans==expected-1 and imu==expected_imu and len(a)>=.95*expected and result['finite'] and result['monotonic'] and result['duration_s']>=.095*expected
