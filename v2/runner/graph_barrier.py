"""Persistent ROS2 endpoint and QoS match probe; sends no sensor measurements."""
import argparse,json,os,time
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--lidar',required=True);p.add_argument('--imu',required=True);p.add_argument('--kind',choices=['livox','pointcloud'],required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--seconds',type=float,default=45.);a=p.parse_args()
    import rclpy
    from rclpy.node import Node
    from rclpy.utilities import get_rmw_implementation_identifier
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from sensor_msgs.msg import Imu,PointCloud2
    if a.kind=='livox':
        from livox_ros_driver2.msg import CustomMsg
        cls=CustomMsg
    else:cls=PointCloud2
    rclpy.init();node=Node('slam_lab_graph_barrier')
    qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
    pubs={a.imu:node.create_publisher(Imu,a.imu,qos),a.lidar:node.create_publisher(cls,a.lidar,qos)}
    start=time.monotonic();result={}
    def endpoints(topic,kind):
        rows=(node.get_subscriptions_info_by_topic(topic) if kind=='sub' else node.get_publishers_info_by_topic(topic))
        return [dict(name=x.node_name,namespace=x.node_namespace,type=x.topic_type,reliability=str(x.qos_profile.reliability),durability=str(x.qos_profile.durability)) for x in rows]
    try:
        while True:
            rclpy.spin_once(node,timeout_sec=.25)
            sub={k:endpoints(k,'sub') for k in pubs};matched={k:v.get_subscription_count() for k,v in pubs.items()}
            odom_pub=endpoints('/lio/odom','pub');odom_sub=endpoints('/lio/odom','sub')
            ready=all(matched[k]>=1 and any(x['name']=='super_lio' for x in sub[k]) for k in pubs) and any(x['name']=='super_lio' for x in odom_pub) and any(x['name']=='run14b_trajectory_recorder' for x in odom_sub)
            result=dict(qualification_pass=ready,probe='persistent rclpy matched publishers; no sensor messages published',elapsed_s=time.monotonic()-start,domain=os.environ.get('ROS_DOMAIN_ID'),discovery_range=os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'),rmw=get_rmw_implementation_identifier(),matched_subscriptions=matched,sensor_subscriptions=sub,odom_publishers=odom_pub,odom_subscriptions=odom_sub,nodes=node.get_node_names_and_namespaces())
            if ready or result['elapsed_s']>=a.seconds:break
    finally:
        a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(result,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    if not result.get('qualification_pass'):raise SystemExit('persistent ROS2 endpoint match failed')
if __name__=='__main__':main()
