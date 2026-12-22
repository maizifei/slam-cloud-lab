"""Real rclpy DDS delivery, simulated /clock and captured state receipts.
This does NOT run LIO, an online matcher, IMU, GNSS, or HF.
"""
import argparse,collections,json,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message,deserialize_message
from rosgraph_msgs.msg import Clock
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from ros_map_bridge import Bridge,QOS,odom,set_time,ns,jsonmsg
from map_bridge_gate import require,stamp,covariance
from c0a_prepare import read,write,REQ

def run_arm(arm,records,local,startup,r):
    prefix='/v2/map_c0a/'+arm
    bridge=Bridge(prefix,r,enable_diagnostic=True);driver=Node('source_'+arm);sink=Node('sink_'+arm)
    ex=SingleThreadedExecutor();[ex.add_node(n) for n in (bridge,driver,sink)]
    clock=driver.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    lp=driver.create_publisher(Odometry,prefix+'/lio_state',QOS)
    rp=driver.create_publisher(String,prefix+'/record',QOS)
    ap=driver.create_publisher(String,prefix+'/approval',QOS)
    status=[];poses=[]
    sp=sink.create_subscription(String,prefix+'/status',lambda m:status.append(json.loads(m.data)),QOS)
    pp=sink.create_subscription(Odometry,prefix+'/pose_candidate',poses.append,QOS)
    def wait(pred,message,seconds=8):
        until=time.monotonic()+seconds
        while not pred() and time.monotonic()<until:ex.spin_once(timeout_sec=.02)
        require(pred(),message)
    def advance(n):
        m=Clock();set_time(m.clock,n)
        end=time.monotonic()+8
        while bridge.get_clock().now().nanoseconds!=n and time.monotonic()<end:
            clock.publish(m);ex.spin_once(timeout_sec=.02)
        require(bridge.get_clock().now().nanoseconds==n,'ROS clock timeout')
    counts=collections.Counter();expected_poses=0
    try:
        wait(lambda:all(p.get_subscription_count()>=1 for p in (clock,lp,rp,ap,bridge.pose_pub,bridge.status_pub)),'DDS discovery failed',20)
        require(bridge.get_parameter('use_sim_time').value is True,'ROS sim time not active')
        for i,rec in enumerate(records):
            n=stamp(rec['stamp_ns']);now=n+r['simulated_delivery_delay_ns']
            advance(now)
            lp.publish(odom(n,'lio_world','imu',local[n][:3],local[n][3:]))
            wait(lambda:bridge.state_stamp==n,'captured LIO stamp not delivered')
            rp.publish(jsonmsg(rec))
            wait(lambda:len(status)==i+1,'status delivery timeout')
            v=status[-1];want='startup_withheld' if i<5 else ('diagnostic_pose' if rec['observation_valid'] else 'matcher_rejected')
            require(v['reason']==want and v['stamp_ns']==str(n) and v['hf_eligible'] is False,'unexpected decision')
            counts[want]+=1
            if want=='diagnostic_pose':
                expected_poses+=1
                wait(lambda:len(poses)>=expected_poses,'pose delivery timeout')
                m=poses[-1];rt=deserialize_message(serialize_message(m),Odometry)
                x=rt.pose.pose;ref=rec['measurement']
                require(ns(rt.header.stamp)==n and rt.header.frame_id=='prior_map' and rt.child_frame_id=='imu','ROS pose time/frame')
                require([x.position.x,x.position.y,x.position.z]==ref['position_m'] and [x.orientation.x,x.orientation.y,x.orientation.z,x.orientation.w]==ref['orientation_xyzw'],'ROS pose payload changed')
                require(list(rt.pose.covariance)==covariance(r['policy']),'ROS covariance changed')
                require(v['source_cloud_sha256']==rec['source_cloud_sha256'],'source cloud receipt')
            if i==4:
                ap.publish(jsonmsg(startup));wait(lambda:bridge.gate.approved_at==now,'approval event missing')
            require(len(poses)==expected_poses,'unexpected pose on rejection')
        until=time.monotonic()+.3
        while time.monotonic()<until:ex.spin_once(timeout_sec=.02)
        require(len(poses)==expected_poses and len(status)==len(records),'unexpected trailing delivery')
        require(not any('NavSatFix' in t or '/rtk/fixed'==name for name,types in driver.get_topic_names_and_types() for t in types),'unexpected GNSS topic')
        return dict(records=len(status),startup_withheld=counts['startup_withheld'],matcher_rejected=counts['matcher_rejected'],diagnostic_pose=counts['diagnostic_pose'],received_poses=len(poses),hf_eligible=0)
    finally:
        for n in (bridge,driver,sink):ex.remove_node(n);n.destroy_node()
        ex.shutdown()

def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args();r=read(REQ)
    local={}
    for l in (a.fixture/'local.txt').read_text().splitlines():
        n,*v=l.split();local[int(n)]=list(map(float,v))
    rows=collections.defaultdict(list)
    for l in (a.fixture/'records.jsonl').read_text().splitlines():
        x=json.loads(l);rows[x['arm']].append(x['record'])
    rclpy.init()
    try:
        results={}
        for arm,rs in rows.items():
            print('ROS transport arm:',arm,flush=True)
            results[arm]=run_arm(arm,rs,local,read(a.fixture/'startup.json'),r)
            print(json.dumps(results[arm],sort_keys=True),flush=True)
    finally:rclpy.shutdown()
    count=lambda k:sum(x[k] for x in results.values())
    e=r['expected'];require(count('records')==e['records'] and count('startup_withheld')==e['startup_withheld'] and count('matcher_rejected')==e['matcher_rejected'] and count('received_poses')==e['diagnostic_poses'] and count('hf_eligible')==0,'DDS aggregate gate')
    q=dict(experiment_id=r['experiment_id'],diagnostic_complete=True,ros_transport_pass=True,source_state_stamp_exact=True,ros_frame_and_covariance_roundtrip=True,arms=results,diagnostic_poses=count('received_poses'),matcher_rejected=count('matcher_rejected'),startup_withheld=count('startup_withheld'),simulated_approval_not_runtime=True,covariance_qualified=False,hf_launched=False,hf_factors=0,gnss_enabled=False,profile_b_qualified=False,independent_accuracy=False,promotion=False)
    a.out.mkdir(parents=True,exist_ok=True);write(a.out/'qualification.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':main()
