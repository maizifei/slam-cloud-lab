#!/usr/bin/env python3
"""Replay immutable C map pose measurements and original IMU, ordered by sensor stamp.
No lidar, GNSS, truth, map fitting or online localizer is present in this bag.
"""
import pathlib,json,hashlib,sqlite3
from decimal import Decimal
import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message,serialize_message
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
S=pathlib.Path("baseline_c/run14c/localization_imu.tum"); O=pathlib.Path("evidence/run14dr1/tape")
rows=[]
for line in S.read_text().splitlines():
    t,*x=line.split();ns=int(Decimal(t)*1000000000);v=list(map(float,x))
    assert len(v)==7 and np.isfinite(v).all() and abs(np.linalg.norm(v[3:])-1)<1e-3
    msg=Odometry();msg.header.frame_id="world";msg.child_frame_id="imu"
    msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(ns,1000000000)
    p=msg.pose.pose.position;q=msg.pose.pose.orientation
    p.x,p.y,p.z,q.x,q.y,q.z,q.w=v
    rows.append((ns,serialize_message(msg)))
assert len(rows)>5700 and all(b[0]>a[0] for a,b in zip(rows,rows[1:]))
assert np.max(np.linalg.norm(np.loadtxt(S)[:,1:4],axis=1))<1000
bags=list(pathlib.Path("data/converted").glob("*.db3"));assert len(bags)==1,bags
w=rb.SequentialWriter();w.open(rb.StorageOptions(uri="data/run14dr1_tape",storage_id="sqlite3"),rb.ConverterOptions("cdr","cdr"))
for i,(n,t) in enumerate([("/livox/imu","sensor_msgs/msg/Imu"),("/lio/odom","nav_msgs/msg/Odometry")],1):
    w.create_topic(rb.TopicMetadata(id=i,name=n,type=t,serialization_format="cdr"))
j=0;n=0;last=-1;first=None
# No lookahead: pose is available 30 ms after scan-end; HF keeps existing 80 ms factor delay.
release_ns=30000000
with sqlite3.connect(f"file:{bags[0]}?mode=ro",uri=True) as db:
    for (blob,) in db.execute("SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name='/livox/imu' ORDER BY m.timestamp,m.id"):
        imu=deserialize_message(blob,Imu);t=imu.header.stamp.sec*1000000000+imu.header.stamp.nanosec
        assert t>last
        if first is None:first=t
        while j<len(rows) and rows[j][0]+release_ns<=t:
            w.write("/lio/odom",rows[j][1],rows[j][0]+release_ns);j+=1
        w.write("/livox/imu",blob,t);last=t;n+=1
# Never invent IMU after sequence shutdown. Drop only pose releases beyond IMU tail.
del w
assert n==119819 and j>=len(rows)-5 and rows[0][0]>first
r=dict(source_sha256=hashlib.sha256(S.read_bytes()).hexdigest(),imu_count=n,pose_source_count=len(rows),pose_written=j,pose_tail_dropped=len(rows)-j,first_imu_ns=first,last_imu_ns=last,pose_release_delay_ns=release_ns,clock="sensor timestamps",gnss_count=0,lidar_count=0)
(O/"tape_manifest.json").write_text(json.dumps(r,indent=2)+"\n");print(r)
