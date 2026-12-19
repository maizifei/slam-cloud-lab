#!/usr/bin/env python3
"""Native ROS2 Jazzy type support + rosbag2 read + actual pub/sub smoke."""
import collections
import json
import pathlib
import subprocess
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py

root=pathlib.Path('i2nav_ready')
out=pathlib.Path('report_native')
out.mkdir(exist_ok=True)
bag=str(root/'bag')
meta=json.loads((root/'conversion.json').read_text())
topics={'/livox/mid360/points':'livox_ros_driver2/msg/CustomMsg',
        '/livox/mid360/imu':'sensor_msgs/msg/Imu',
        '/novatel/oem7/fix':'sensor_msgs/msg/NavSatFix',
        '/ublox/f9p/fix':'sensor_msgs/msg/NavSatFix'}
types={topic:get_message(typ) for topic,typ in topics.items()}

def ns(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

def check(topic,msg):
    if topic.endswith('/points'):
        assert msg.point_num==len(msg.points)>0
        assert abs(msg.timebase-ns(msg))<1000
        assert msg.header.frame_id=='mid360'
    elif topic.endswith('/imu'):
        assert msg.header.frame_id=='mid360_imu_flu'
        assert np.isfinite([msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z,msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z]).all()
    else:
        assert np.isfinite([msg.latitude,msg.longitude,msg.altitude]).all()

reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag,storage_id='sqlite3'),
            rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
actual={x.name:x.type for x in reader.get_all_topics_and_types()}
assert actual==topics,actual
offline=collections.Counter()
while reader.has_next() and min(offline.get(t,0) for t in topics)<3:
    topic,data,t=reader.read_next()
    if offline[topic]>=3: continue
    m=deserialize_message(data,types[topic])
    check(topic,m)
    assert ns(m)==t
    offline[topic]+=1
assert all(offline[t]==3 for t in topics),offline
del reader
print('NATIVE_OFFLINE',dict(offline),flush=True)

rclpy.init()
node=Node('i2nav_native_smoke')
received=collections.Counter()
first={}; last={}; errors=[]
def make_callback(topic):
    def callback(msg):
        try:
            check(topic,msg)
            now=ns(msg)
            if topic in last: assert now>last[topic],(topic,now,last[topic])
            first.setdefault(topic,now); last[topic]=now
            received[topic]+=1
        except Exception as e:
            errors.append(repr(e))
    return callback
subs=[node.create_subscription(types[t],t,make_callback(t),qos_profile_sensor_data) for t in topics]
cmd=['ros2','bag','play',bag,'--start-offset','30','--playback-duration','12','--delay','3','--rate','1','--disable-keyboard-controls']
with (out/'player.log').open('w') as log:
    player=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+60
    try:
        while player.poll() is None and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
        for _ in range(50): rclpy.spin_once(node,timeout_sec=.02)
        if player.poll() is None:
            player.terminate()
            player.wait(timeout=10)
            raise RuntimeError('player timeout')
    finally:
        if player.poll() is None: player.kill()
        node.destroy_node()
        rclpy.shutdown()
result={'offlinedeserialized':dict(offline),'playback_duration_s':12,'playback_start_offset_s':30,'player_exit_code':player.returncode,'received':dict(received),'first_ns':first,'last_ns':last,'errors':errors,
        'minimum_acceptable':{'/livox/mid360/points':80,'/livox/mid360/imu':1500,'/novatel/oem7/fix':8,'/ublox/f9p/fix':8},
        'type_support':'ROS2 Jazzy with official pinned Livox message definitions, no hardware node'}
(out/'native.json').write_text(json.dumps(result,indent=2))
print('NATIVE_PLAYBACK',json.dumps(result),flush=True)
assert player.returncode==0 and not errors and all(received[t]>=n for t,n in result['minimum_acceptable'].items()),result
