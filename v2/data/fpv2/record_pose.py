"""Estimator-only TUM recorder; use measurement stamps and preserve all samples."""
import sys
from pathlib import Path
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
def main():
    out=Path(sys.argv[1]);rclpy.init();node=Node('run14b_trajectory_recorder')
    with (out/'trajectory.tum').open('w', buffering=1) as f:
        def cb(msg):
            h=msg.header.stamp;p=msg.pose.pose.position;q=msg.pose.pose.orientation
            f.write(f'{h.sec}.{h.nanosec:09d} {p.x:.10g} {p.y:.10g} {p.z:.10g} {q.x:.10g} {q.y:.10g} {q.z:.10g} {q.w:.10g}\n')
        sub=node.create_subscription(Odometry,'/lio/odom',cb,100)
        try:rclpy.spin(node)
        except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
