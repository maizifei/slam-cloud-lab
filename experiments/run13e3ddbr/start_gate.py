#!/usr/bin/env python3
"""Require actual paused player and stable matching RELIABLE endpoints before replay."""
import json,sys,time
from pathlib import Path
import rclpy
from rclpy.qos import ReliabilityPolicy,DurabilityPolicy
from rosbag2_interfaces.srv import IsPaused,Resume
LINKS={
    "/vehicle_8/novatel_top/rawimux":("rosbag2_player","super_lio","sensor_msgs/msg/Imu"),
    "/vehicle_8/luminar_front_points":("rosbag2_player","super_lio","sensor_msgs/msg/PointCloud2"),
    "/lio/odom":("super_lio","racecar_lio_output_capture","nav_msgs/msg/Odometry"),
}
def endpoint(e):
    return dict(name=e.node_name,namespace=e.node_namespace,type=e.topic_type,
                reliability=e.qos_profile.reliability.name,durability=e.qos_profile.durability.name,
                gid=list(e.endpoint_gid))
def snapshot(n):
    rows={};ok=True
    for topic,(pub,sub,typ) in LINKS.items():
        pubs=[endpoint(e) for e in n.get_publishers_info_by_topic(topic)]
        subs=[endpoint(e) for e in n.get_subscriptions_info_by_topic(topic)]
        rows[topic]=dict(publishers=pubs,subscriptions=subs)
        def good(v,name):
            return (len(v)==1 and v[0]["name"]==name and v[0]["type"]==typ and v[0]["reliability"]=="RELIABLE"
                    and v[0]["durability"]=="VOLATILE")
        ok=ok and good(pubs,pub) and good(subs,sub)
    rows["/clock"]=dict(publishers=[e.node_name for e in n.get_publishers_info_by_topic("/clock")])
    return ok and "rosbag2_player" in rows["/clock"]["publishers"],rows
def call(n,c,request):
    f=c.call_async(request);rclpy.spin_until_future_complete(n,f,timeout_sec=8.)
    if not f.done() or f.result() is None:raise RuntimeError("player service timeout")
    return f.result()
def main(out):
    rclpy.init(args=[])
    n=rclpy.create_node("racecar_ddbr_start_gate")
    log={"ready":False,"resumed":False}
    try:
        paused=n.create_client(IsPaused,"/rosbag2_player/is_paused")
        resume=n.create_client(Resume,"/rosbag2_player/resume")
        start=time.monotonic();stable=None
        while time.monotonic()-start<75.:
            rclpy.spin_once(n,timeout_sec=.15)
            ok,log["endpoints"]=snapshot(n)
            if ok and paused.service_is_ready() and resume.service_is_ready():
                stable=stable or time.monotonic()
                if time.monotonic()-stable>=4.:break
            else:stable=None
        else:raise RuntimeError("stable reliable graph not ready within 75 seconds")
        if not call(n,paused,IsPaused.Request()).paused:raise RuntimeError("player not paused before resume")
        log["ready"]=True;log["stable_seconds"]=time.monotonic()-stable
        log["wait_seconds"]=time.monotonic()-start
        call(n,resume,Resume.Request())
        if call(n,paused,IsPaused.Request()).paused:raise RuntimeError("player did not resume")
        log["resumed"]=True
    except Exception as e:
        log["error"]=str(e);raise
    finally:
        out.write_text(json.dumps(log,indent=2)+"\n");print(json.dumps(log,indent=2),flush=True)
        n.destroy_node();rclpy.shutdown()
if __name__=="__main__":main(Path(sys.argv[1]))
