"""ROS1 standard field mapping, no direct rosbags ros1_to_cdr conversion.
Readback equality is checked against the decoded actual source object.
"""
import array,struct
from sensor_msgs.msg import Imu,PointCloud2,PointField,NavSatFix
from rclpy.serialization import serialize_message,deserialize_message
CLASSES={'sensor_msgs/msg/PointCloud2':PointCloud2,'sensor_msgs/msg/Imu':Imu,'sensor_msgs/msg/NavSatFix':NavSatFix}
CLOUD=('height','width','is_bigendian','point_step','row_step','is_dense')
VECTORS={'orientation':'xyzw','angular_velocity':'xyz','linear_acceleration':'xyz'}
def sig(m,typ):
    h=(int(m.header.stamp.sec),int(m.header.stamp.nanosec),str(m.header.frame_id))
    if typ.endswith('/PointCloud2'):
        return (h,tuple(getattr(m,k) for k in CLOUD),tuple((f.name,int(f.offset),int(f.datatype),int(f.count)) for f in m.fields),bytes(m.data))
    if typ.endswith('/Imu'):
        # compare floats bitwise, including native NaN covariance sentinels
        return (h,tuple(struct.pack('<'+'d'*(len(axes)+9),*[float(getattr(getattr(m,k),a)) for a in axes],*[float(v) for v in getattr(m,k+'_covariance')]) for k,axes in VECTORS.items()))
    assert typ.endswith('/NavSatFix')
    return (h,int(m.status.status),int(m.status.service),struct.pack('<12d',float(m.latitude),float(m.longitude),float(m.altitude),*[float(x) for x in m.position_covariance]),int(m.position_covariance_type))
def convert(source,typ):
    m=CLASSES[typ]();m.header.stamp.sec=int(source.header.stamp.sec);m.header.stamp.nanosec=int(source.header.stamp.nanosec);m.header.frame_id=str(source.header.frame_id)
    if typ.endswith('/PointCloud2'):
        for k in CLOUD:
            v=getattr(source,k);setattr(m,k,bool(v) if k in ('is_bigendian','is_dense') else int(v))
        assert m.height>0 and m.width>0 and len(source.data)==m.row_step*m.height and m.row_step>=m.point_step*m.width
        m.fields=[PointField(name=str(f.name),offset=int(f.offset),datatype=int(f.datatype),count=int(f.count)) for f in source.fields]
        m.data=array.array('B',bytes(source.data))
    elif typ.endswith('/Imu'):
        for k,axes in VECTORS.items():
            for a in axes:setattr(getattr(m,k),a,float(getattr(getattr(source,k),a)))
            setattr(m,k+'_covariance',[float(v) for v in getattr(source,k+'_covariance')])
    else:
        m.status.status=int(source.status.status);m.status.service=int(source.status.service)
        m.latitude=float(source.latitude);m.longitude=float(source.longitude);m.altitude=float(source.altitude)
        m.position_covariance=[float(v) for v in source.position_covariance];m.position_covariance_type=int(source.position_covariance_type)
    cdr=serialize_message(m)
    assert sig(source,typ)==sig(deserialize_message(cdr,CLASSES[typ]),typ),'ROS1 field to ROS2 CDR semantic mismatch'
    return m,cdr
def smoke():
    from rosbags.typesys import Stores,get_typestore
    store=get_typestore(Stores.ROS1_NOETIC)
    head=struct.pack('<IIII',12,1670000000,123456789,3)+b'imu'
    # Test actual ROS1 serialization layout, including header seq and exact covariance.
    raw=head+struct.pack('<37d',*[float(i)/17 for i in range(37)])
    typ='sensor_msgs/msg/Imu';source=store.deserialize_ros1(raw,typ);m,cdr=convert(source,typ)
    assert m.header.stamp.nanosec==123456789 and m.header.frame_id=='imu'
    # Full standard PointCloud2 wire layout: one row, one point, float32 x, uint32 t.
    header=struct.pack('<IIII',10,1670000000,5,5)+b'lidar'
    fields=struct.pack('<I',2)
    for name,off,code in ((b'x',0,7),(b't',4,6)):
        fields+=struct.pack('<I',len(name))+name+struct.pack('<IBI',off,code,1)
    data=struct.pack('<fI',1.25,98765432)
    raw=header+struct.pack('<II',1,1)+fields+struct.pack('<BIII',0,8,8,8)+data+struct.pack('<B',1)
    typ='sensor_msgs/msg/PointCloud2';src=store.deserialize_ros1(raw,typ);m,cdr=convert(src,typ);assert bytes(m.data)==data
    raw=head+struct.pack('<bH12dB',0,1,*[float(i)/17 for i in range(12)],3)
    typ='sensor_msgs/msg/NavSatFix';src=store.deserialize_ros1(raw,typ);m,cdr=convert(src,typ)
    assert m.position_covariance_type==3 and m.status.service==1
    print('PASS: three ROS1 wire fixtures -> explicit ROS2 field mapping -> independent CDR readback')
if __name__=='__main__':smoke()
