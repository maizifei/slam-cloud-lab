#!/usr/bin/env python3
"""Resume only after Jazzy player is paused and the reliable graph is stable."""
import json,sys,time
from pathlib import Path
import rclpy
from rclpy.qos import ReliabilityPolicy
from rosbag2_interfaces.srv import IsPaused, Resume

PLAYER="rosbag2_player"
HF="rtk_hf_estimator"
LIO="super_lio"
LINKS={
    "/livox/imu":(PLAYER,{HF,LIO}),
    "/rtk/livox_lidar":(PLAYER,{LIO}),
    "/rtk/fixed":(PLAYER,{HF}),
    "/lio/odom":(LIO,{HF}),
}
def snapshot(n):
    rows={}
    ok=True
    for topic,(publisher,subscribers) in LINKS.items():
        def endpoint(e):
            return dict(name=e.node_name,namespace=e.node_namespace,reliability=e.qos_profile.reliability.name,
                        gid=list(e.endpoint_gid))
        pubs=n.get_publishers_info_by_topic(topic)
        subs=n.get_subscriptions_info_by_topic(topic)
        rows[topic]=dict(publishers=[endpoint(e) for e in pubs],subscriptions=[endpoint(e) for e in subs])
        actual_p={e.node_name for e in pubs if e.qos_profile.reliability==ReliabilityPolicy.RELIABLE}
        actual_s={e.node_name for e in subs if e.qos_profile.reliability==ReliabilityPolicy.RELIABLE}
        ok=ok and len(pubs)==1 and len(subs)==len(subscribers) and actual_p=={publisher} and actual_s==subscribers
    rows["/clock"]=dict(publishers=[e.node_name for e in n.get_publishers_info_by_topic("/clock")])
    return ok and PLAYER in rows["/clock"]["publishers"],rows
def call(n,c,req):
    future=c.call_async(req)
    rclpy.spin_until_future_complete(n,future,timeout_sec=8.)
    assert future.done() and future.result() is not None, "player service timeout"
    return future.result()
def main(out):
    rclpy.init()
    n=rclpy.create_node("r2r2_start_gate")
    try:
        paused=n.create_client(IsPaused,"/rosbag2_player/is_paused")
        resume=n.create_client(Resume,"/rosbag2_player/resume")
        start=time.monotonic(); stable=None
        log=dict(ready=False,resumed=False)
        try:
            while time.monotonic()-start<75.:
                rclpy.spin_once(n,timeout_sec=.15)
                ok,rows=snapshot(n)
                log["endpoints"]=rows
                if ok and paused.service_is_ready() and resume.service_is_ready():
                    stable=stable or time.monotonic()
                    if time.monotonic()-stable>=4.:
                        break
                else:
                    stable=None
            else:
                raise RuntimeError("reliable graph not ready within 75 seconds")
            assert call(n,paused,IsPaused.Request()).paused,"player is not paused before resume"
            log["ready"]=True
            log["stable_seconds"]=time.monotonic()-stable
            log["wait_seconds"]=time.monotonic()-start
            call(n,resume,Resume.Request())
            assert not call(n,paused,IsPaused.Request()).paused,"player did not resume"
            log["resumed"]=True
        finally:
            out.write_text(json.dumps(log,indent=2)+"\n")
            print(json.dumps(log,indent=2),flush=True)
    finally:
        n.destroy_node()
        rclpy.shutdown()
if __name__=="__main__":
    main(Path(sys.argv[1]))
