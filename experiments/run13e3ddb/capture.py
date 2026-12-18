#!/usr/bin/env python3
import csv,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from nav_msgs.msg import Odometry
out=Path(sys.argv[1]);ready=Path(sys.argv[2])
rclpy.init(args=[])
node=Node("racecar_lio_output_capture")
q=QoSProfile(depth=200,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
with out.open("w",newline="",buffering=1) as f:
    w=csv.writer(f);w.writerow(["stamp_ns","frame","child","px","py","pz","qx","qy","qz","qw","vx","vy","vz","arrival_monotonic_ns"])
    def cb(m):
        p=m.pose.pose.position;o=m.pose.pose.orientation;v=m.twist.twist.linear;t=m.header.stamp
        w.writerow([int(t.sec)*10**9+int(t.nanosec),m.header.frame_id,m.child_frame_id,p.x,p.y,p.z,o.x,o.y,o.z,o.w,v.x,v.y,v.z,time.monotonic_ns()])
    sub=node.create_subscription(Odometry,"/lio/odom",cb,q)
    ready.touch()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
