#!/usr/bin/env python3
"""Small deliberately synthetic bag used solely for native DDS startup/receipt gates.
No usable LiDAR geometry or GNSS fix; it must never be evaluated for accuracy.
"""
import json,sys
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu,NavSatFix
from livox_ros_driver2.msg import CustomMsg

p=Path(sys.argv[1]);e=Path(sys.argv[2]);e.mkdir(parents=True,exist_ok=True)
if p.exists():raise FileExistsError(p)
w=rb.SequentialWriter()
w.open(rb.StorageOptions(uri=str(p),storage_id="sqlite3"),rb.ConverterOptions("cdr","cdr"))
topics=[("/livox/imu","sensor_msgs/msg/Imu"),("/rtk/livox_lidar","livox_ros_driver2/msg/CustomMsg"),("/rtk/fixed","sensor_msgs/msg/NavSatFix")]
for i,(n,t) in enumerate(topics,1):
    w.create_topic(rb.TopicMetadata(id=i,name=n,type=t,serialization_format="cdr"))
base=1700000000000000000
counts={"imu":0,"lidar":0,"gnss":0}
def write(key,topic,m,t,frame):
    m.header.stamp.sec,m.header.stamp.nanosec=divmod(t,10**9)
    m.header.frame_id=frame
    w.write(topic,serialize_message(m),t)
    counts[key]+=1
for i in range(1000):
    t=base+i*5_000_000
    m=Imu();m.linear_acceleration.z=9.80665
    write("imu",topics[0][0],m,t,"imu")
    if i%20==0:
        m=CustomMsg();m.timebase=t;m.point_num=0
        write("lidar",topics[1][0],m,t,"livox")
    if i%100==0:
        m=NavSatFix();m.status.status=-1;m.latitude=m.longitude=m.altitude=float('nan')
        write("gnss",topics[2][0],m,t,"gnss")
del w
assert (p/"metadata.yaml").is_file()
(p/"TRANSPORT_FIXTURE_ONLY").write_text("Synthetic empty LiDAR, no-fix GNSS; transport only, not algorithm evidence.\n")
(e/"fixture-conversion.json").write_text(json.dumps({"written":{"/livox/imu":counts["imu"],"/livox/lidar":counts["lidar"],"/gnss/fix":counts["gnss"]},"scope":"transport fixture only"},indent=2)+"\n")
print("transport-only fixture counts",counts)
