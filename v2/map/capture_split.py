"""Record immutable same-message deskewed IMU cloud + local LIO pose. No publisher."""
import sys, math, pathlib
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from super_lio.msg import CloudPose

def stamp(h):
    return h.stamp.sec*10**9+h.stamp.nanosec
def pose(p):
    v=[p.position.x,p.position.y,p.position.z,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
    if not all(math.isfinite(x) for x in v) or abs(np.linalg.norm(v[3:])-1)>.002:raise ValueError('pose invalid')
    return v
def pcd(path,xyz):
    xyz=np.asarray(xyz,dtype='<f4')
    header=f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n'
    with path.open('wb') as f:f.write(header.encode());f.write(xyz.tobytes())
class Capture(Node):
    def __init__(self,root):
        super().__init__('run14b_trajectory_recorder');self.root=root;self.n=0
        self.packets=(root/'packets.txt').open('w',buffering=1);self.odom=(root/'local.txt').open('w',buffering=1)
        self.create_subscription(CloudPose,'/lio/map_observation_input',self.packet,20)
        self.create_subscription(Odometry,'/lio/odom',self.local,100)
        (root/'recorder.ready').touch()
    def packet(self,m):
        c=m.cloud;v=pose(m.pose)
        if c.header.frame_id!='imu' or c.is_bigendian:raise ValueError('cloud frame or endian invalid')
        f={x.name:x for x in c.fields}
        if any(f[k].datatype!=7 or f[k].count!=1 for k in ('x','y','z')):raise ValueError('XYZ layout')
        dtype=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,offsets=[f[k].offset for k in ('x','y','z')],itemsize=c.point_step))
        a=np.ndarray((c.height,c.width),dtype=dtype,buffer=memoryview(c.data),strides=(c.row_step,c.point_step))
        xyz=np.stack([a[k].reshape(-1) for k in ('x','y','z')],axis=1)
        xyz=xyz[np.isfinite(xyz).all(axis=1)]
        if len(xyz)<50:raise ValueError('too few points')
        file=f'scan-{self.n:04d}.pcd';self.n+=1
        pcd(self.root/file,xyz)
        self.packets.write(f'{file} {stamp(c.header)} '+' '.join(map(str,v))+'\n')
    def local(self,m):
        self.odom.write(str(stamp(m.header))+' '+' '.join(map(str,pose(m.pose.pose)))+'\n')
def main():
    rclpy.init();n=Capture(pathlib.Path(sys.argv[1]))
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.packets.close();n.odom.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
