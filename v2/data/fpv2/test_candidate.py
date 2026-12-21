import copy,hashlib,unittest
from pathlib import Path
from normalize_candidate import resolve,REQUEST,read,fingerprint,from_ros2,to_ros2
import gdrive
class Candidate(unittest.TestCase):
    def test_request_and_provider_boundaries(self):
        r=read(REQUEST);s=resolve(r)
        self.assertEqual(len(s['contract_key']),64)
        self.assertEqual(sum(s['sequence_lock']['counts'].values()),64063)
        self.assertFalse(any('gnss' in k for k in s['topics']))
        for key,val in [('promotion',True),('executable_catalog',True),('source_run',42)]:
            x=copy.deepcopy(r);x[key]=val
            with self.assertRaises(ValueError):resolve(x)
        for p in ('../x','a/../b','/root','a//b','a\\b','a:b'):
            with self.assertRaises(ValueError):gdrive.relative(p)
        self.assertEqual(gdrive.relative('data/a.7z'),'data/a.7z')
        self.assertEqual(gdrive.config('[gdrive]\ntype = drive\n','gdrive'),'[gdrive]\ntype = drive\n')
        with self.assertRaises(ValueError):gdrive.config('[gdrive]\ntype = local','gdrive')
    def test_semantic_hash(self):
        v=dict(header=dict(stamp=100,frame_id='lidar'),height=1,width=1,is_bidg=False,is_bigendian=False,point_step=4,row_step=4,is_dense=True,fields=[dict(name='t',offset=0,datatype=6,count=1)],data=b'abcd')
        def h(x,stamp=99):
            a=hashlib.sha256();fingerprint(a,stamp,'sensor_msgs/PointCloud2',x);return a.hexdigest()
        base=h(v)
        v2=copy.deepcopy(v);v2['header']['seq']=42;self.assertEqual(base,h(v2))
        for k,change in [('data',b'abce'),('width',2),('header',dict(stamp=101,frame_id='lidar')),('fields',[dict(name='t',offset=0,datatype=7,count=1)])]:
            x=copy.deepcopy(v);x[k]=change;self.assertNotEqual(base,h(x))
        self.assertNotEqual(base,h(v,100))
    def test_ros2_roundtrip_if_installed(self):
        try:
            from sensor_msgs.msg import PointCloud2,Imu
            from rclpy.serialization import serialize_message,deserialize_message
        except ImportError:self.skipTest('ROS2 runtime test is executed in Jazzy CI')
        cloud=dict(header=dict(stamp=1_700_000_000_000_000_123,frame_id='ouster00'),height=128,width=1024,is_bigendian=False,point_step=48,row_step=49152,is_dense=False,fields=[dict(name='t',offset=20,datatype=6,count=1)],data=bytes([7])*6291456)
        imu=dict(header=dict(stamp=1_700_000_000_000_000_456,frame_id='imu'))
        for k,axes in [('orientation','xyzw'),('angular_velocity','xyz'),('linear_acceleration','xyz')]:
            imu[k]={a:float(i)+.125 for i,a in enumerate(axes)};imu[k+'_covariance']=[-1.]+[.01]*8
        for typ,cls,v in [('sensor_msgs/PointCloud2',PointCloud2,cloud),('sensor_msgs/Imu',Imu,imu)]:
            decoded=from_ros2(deserialize_message(serialize_message(to_ros2(v,typ)),cls),typ)
            a=hashlib.sha256();b=hashlib.sha256();fingerprint(a,1,typ,v);fingerprint(b,1,typ,decoded)
            self.assertEqual(a.digest(),b.digest())
if __name__=='__main__':unittest.main()
