"""Map-4J D07 native sensor-only replay; archive normalized IMU CDR and actual LIO callback epochs."""
import sys,time,json,subprocess,signal,sqlite3,hashlib,os
from pathlib import Path
import numpy as np,yaml,rclpy,rosbag2_py
from rclpy.serialization import deserialize_message,serialize_message
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu,PointCloud2
from livox_ros_driver2.msg import CustomMsg,CustomPoint
from nav_msgs.msg import Odometry
bag=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(exist_ok=True)
params=yaml.safe_load(Path('lio_ws/src/upstream/src/super_lio/config/livox_360.yaml').read_text())
p=params['/**']['ros__parameters']
sys.path.insert(0,str(Path("v2/data/mag4d").resolve()))
from contract_loader import super_lio
generated=super_lio(Path("v2/data/mag4d").resolve())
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
rows=[]; dispatched_bag_ns=None; low=(out/"lio-odom.jsonl").open("w",buffering=1)
db=sqlite3.connect(out/"normalized-imu.sqlite");db.execute("CREATE TABLE packets(seq INTEGER PRIMARY KEY,stamp_ns INTEGER,bag_ns INTEGER,frame TEXT,data BLOB)")
def cb(m):
    q=m.pose.pose.orientation;v=m.pose.pose.position
    t=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec);pose=[v.x,v.y,v.z,q.x,q.y,q.z,q.w]
    rows.append([t*1e-9,*pose]);low.write(json.dumps(dict(stamp_ns=t,recv_mono_ns=time.monotonic_ns(),dispatch_bag_ns=dispatched_bag_ns,frame=m.header.frame_id,child=m.child_frame_id,pose=pose),allow_nan=False)+"\n")
sub=node.create_subscription(Odometry,'/lio/odom',cb,qos_profile_sensor_data)
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
base=None;start=None;schedule_ns=None;scans=0;imu=0;skipped=0;clipped=0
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
            if base is None: base=t;schedule_ns=time.monotonic_ns();start=schedule_ns/1e9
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
            pub.publish(m);dispatched_bag_ns=t
            if topic=="/livox/imu":
                ts=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
                db.execute("INSERT INTO packets VALUES(?,?,?,?,?)",(imu,ts,t,m.header.frame_id,bytes(raw)))
            rclpy.spin_once(node,timeout_sec=0)
        deadline=time.monotonic()+8
        while time.monotonic()<deadline and proc.poll() is None:rclpy.spin_once(node,timeout_sec=.05)
        alive=proc.poll() is None
    finally:
        if proc.poll() is None:
            import os
            os.killpg(proc.pid,signal.SIGINT)
            try:proc.wait(15)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        node.destroy_node();rclpy.shutdown();db.commit();db.close();low.close()
a=np.asarray(rows).reshape(-1,8)
result=dict(scans=scans,imu=imu,skipped_first=skipped,intensity_clipped=clipped,odom=len(a),alive=alive,finite=bool(np.isfinite(a).all()),monotonic=bool((np.diff(a[:,0])>0).all()),duration_s=float(a[-1,0]-a[0,0]) if len(a)>1 else 0,pose_frame='imu',promotion=False)
(out/'smoke.json').write_text(json.dumps(result,indent=2));print(json.dumps(result))
np.save(out/'estimate.npy',a)
(out/"native-receipt.json").write_text(json.dumps(dict(stage="Map-4J-D07-native",first_bag_ns=base,schedule_mono_ns=schedule_ns,lio_outputs=len(rows),imu_packets=imu,normalized_imu_SI=True,source_header_untouched=True,lio_callback_capture=True,native_sensor_qos="sensor_data",native_imu_exact_callback_not_certified=True,reference=False,map=False,gnss=False),indent=2)+"\n")
expected=int(sys.argv[3]); expected_imu=int(sys.argv[4])
assert alive and scans==expected-1 and imu==expected_imu and len(a)>=.95*expected and result['finite'] and result['monotonic'] and result['duration_s']>=.095*expected

