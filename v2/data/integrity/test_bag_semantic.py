import unittest,copy,hashlib
from types import SimpleNamespace
from bag_semantic import payload,compare,VERSION
class M(SimpleNamespace):
    def get_fields_and_field_types(self):return {k:'' for k in vars(self)}
def header():return M(stamp=M(sec=3,nanosec=4),frame_id='sensor')
def pt():return M(offset_time=2,x=1.25,y=-2.,z=3.,reflectivity=5,tag=1,line=3)
def imu():return M(header=header(),orientation=M(x=0.,y=0.,z=0.,w=1.),orientation_covariance=[0.]*9,angular_velocity=M(x=1.,y=2.,z=3.),angular_velocity_covariance=[0.]*9,linear_acceleration=M(x=0.,y=0.,z=9.8),linear_acceleration_covariance=[0.]*9)
def lidar():return M(header=header(),timebase=123,point_num=2,lidar_id=0,rsvd=[0,0,0],points=[pt(),pt()])
def fix():return M(header=header(),status=M(status=0,service=1),latitude=2.,longitude=3.,altitude=4.,position_covariance=[0.]*9,position_covariance_type=2)
class Semantic(unittest.TestCase):
    def test_every_kind(self):
        for typ,f,change in [('sensor_msgs/msg/Imu',imu,lambda m:m.angular_velocity_covariance.__setitem__(3,.3)),('sensor_msgs/msg/NavSatFix',fix,lambda m:setattr(m.status,'service',2)),('livox_ros_driver2/msg/CustomMsg',lidar,lambda m:setattr(m.points[-1],'offset_time',3))]:
            m=f();b=payload(m,typ);change(m);self.assertNotEqual(b,payload(m,typ))
            m=f();m.header.stamp.nanosec+=1;self.assertNotEqual(b,payload(m,typ))
            m=f();m.extra=0
            with self.assertRaises(ValueError):payload(m,typ)
    def test_representation_not_semantics(self):
        a=dict(version=VERSION,file_sha256='a',metadata_sha256='m',logical=dict(topics={'t':{'ordered_sha256':'a'}}),cdr='A')
        b=copy.deepcopy(a);b['cdr']='B';b['file_sha256']='b'
        self.assertTrue(compare(a,b)['logical_equal']);self.assertFalse(compare(a,b)['cdr_equal'])
        b['logical']['topics']['t']['ordered_sha256']='b';self.assertFalse(compare(a,b)['logical_equal'])
    def test_ros_roundtrip_if_available(self):
        try:
            from rclpy.serialization import serialize_message,deserialize_message
            from sensor_msgs.msg import Imu,NavSatFix
            from livox_ros_driver2.msg import CustomMsg,CustomPoint
        except ImportError:self.skipTest('Jazzy message runtime tested in workflow')
        m=CustomMsg();m.points=[CustomPoint(offset_time=10,x=1.25,y=-2.,z=3.,reflectivity=2,tag=1,line=5)];m.point_num=1
        for typ,obj in [('sensor_msgs/msg/Imu',Imu()),('sensor_msgs/msg/NavSatFix',NavSatFix()),('livox_ros_driver2/msg/CustomMsg',m)]:
            b=serialize_message(obj);self.assertEqual(payload(obj,typ),payload(deserialize_message(b,type(obj)),typ))
if __name__=='__main__':unittest.main()
