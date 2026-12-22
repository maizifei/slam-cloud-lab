"""ROS2 diagnostic bridge; no production topic or HF subscription.
Input metadata is one JSON message, output pose/time/frames/noise is one Odometry.
Twist is not a measurement and must never be consumed from this topic.
"""
import json
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from map_bridge_gate import Gate,stamp,require

QOS=QoSProfile(depth=32,reliability=ReliabilityPolicy.RELIABLE)

def ns(t):return t.sec*10**9+t.nanosec

def set_time(t,n):
    t.sec,t.nanosec=divmod(n,10**9)

def odom(n,frame,child,p,q,cov=None):
    m=Odometry();set_time(m.header.stamp,n);m.header.frame_id=frame;m.child_frame_id=child
    v=m.pose.pose;v.position.x,v.position.y,v.position.z=map(float,p)
    v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w=map(float,q)
    if cov is not None:m.pose.covariance=list(cov)
    # Twist fields are placeholders, not measurements; no output to an HF topic.
    return m

def jsonmsg(x):return String(data=json.dumps(x,allow_nan=False,sort_keys=True))

class Bridge(Node):
    def __init__(self,prefix,config,*,enable_diagnostic=False):
        super().__init__('map_bridge_'+prefix.split('/')[-1],parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.gate=Gate(config,enable_diagnostic=enable_diagnostic);self.state_stamp=None
        self.pose_pub=self.create_publisher(Odometry,prefix+'/pose_candidate',QOS)
        self.status_pub=self.create_publisher(String,prefix+'/status',QOS)
        self.local_sub=self.create_subscription(Odometry,prefix+'/lio_state',self.local,QOS)
        self.record_sub=self.create_subscription(String,prefix+'/record',self.record,QOS)
        self.approval_sub=self.create_subscription(String,prefix+'/approval',self.approve,QOS)
    def local(self,m):
        require(m.header.frame_id=='lio_world' and m.child_frame_id=='imu','unexpected local pose frame')
        n=ns(m.header.stamp)
        require(self.state_stamp is None or n>self.state_stamp,'local stamp not increasing')
        self.state_stamp=n
    def approve(self,m):
        d=json.loads(m.data)
        self.gate.approve(d['receipt'],self.get_clock().now().nanoseconds,int(d['input_end_ns']))
    def record(self,m):
        r=json.loads(m.data);v=self.gate.process(r,self.get_clock().now().nanoseconds,self.state_stamp)
        if v['pose'] is not None:
            p=v['pose'];msg=odom(stamp(v['stamp_ns']),self.gate.c['parent_frame'],self.gate.c['child_frame'],p['position_m'],p['orientation_xyzw'],p['covariance_6x6'])
            self.pose_pub.publish(msg)
        del v['pose'];self.status_pub.publish(jsonmsg(v))
