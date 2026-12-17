#!/usr/bin/env python3
"""Record scan-rate IMU pose, no estimator feedback."""
import pathlib, sys, math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
out=pathlib.Path(sys.argv[1])
rclpy.init()
node=Node("run14b_trajectory_recorder")
with (out/"mapping_imu.tum").open("w",buffering=1) as f:
    def cb(msg):
        assert msg.header.frame_id=="world",msg.header.frame_id
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        vals=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
        assert all(math.isfinite(v) for v in vals)
        stamp=f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"
        f.write(stamp+" "+" ".join(format(x,".17g") for x in vals)+"\n")
    sub=node.create_subscription(Odometry,"/lio/odom",cb,QoSProfile(depth=1000,reliability=ReliabilityPolicy.RELIABLE))
    def ready():
        if node.count_publishers("/lio/odom") > 0:
            (out/"recorder.ready").touch()
    timer=node.create_timer(.2,ready)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
node.destroy_node()
if rclpy.ok():rclpy.shutdown()
