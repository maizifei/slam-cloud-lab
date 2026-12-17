import sys,time,json,xml.etree.ElementTree as ET
from pathlib import Path
import yaml,rospy,tf2_ros
from tf.transformations import quaternion_from_euler
from geometry_msgs.msg import TransformStamped
from rosgraph_msgs.msg import Clock
urdf=ET.fromstring(yaml.safe_load(Path(sys.argv[1]).read_text())["anymal_description"])
required={"imu_joint":("base","imu_link"),"base_to_lidar_parent":("base","lidar_parent"),"lidar_parent_to_lidar":("lidar_parent","lidar")}
joints={j.attrib["name"]:j for j in urdf.findall("joint")}
rospy.init_node("run15b_static_and_clock")
messages=[]; evidence={}
for n,(parent,child) in required.items():
    j=joints[n]; assert j.attrib["type"]=="fixed"
    assert j.find("parent").attrib["link"]==parent and j.find("child").attrib["link"]==child
    o=j.find("origin"); xyz=list(map(float,o.attrib["xyz"].split())); rpy=list(map(float,o.attrib["rpy"].split()))
    q=quaternion_from_euler(*rpy)
    t=TransformStamped();t.header.frame_id=parent;t.child_frame_id=child
    t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=xyz
    t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=q
    messages.append(t);evidence[n]={"parent":parent,"child":child,"xyz":xyz,"rpy":rpy,"xyzw":list(q)}
Path(sys.argv[2]).write_text(json.dumps(evidence,indent=2))
b=tf2_ros.StaticTransformBroadcaster();b.sendTransform(messages)
pub=rospy.Publisher("/clock",Clock,queue_size=1,latch=True)
start=time.monotonic()
earliest=1686598012.207317844
while not rospy.is_shutdown():
    if not Path(sys.argv[3]).exists():
        t=min(earliest-0.2,earliest-25+time.monotonic()-start)
        pub.publish(Clock(clock=rospy.Time.from_sec(t)))
    time.sleep(.04)
