#!/usr/bin/env python3
"""Verify every sensor callback stamp (including all startup and tail samples)."""
import json,sqlite3,sys
from pathlib import Path
IDS=("C00","C10","C01","C11")
COUNTS={"imu":175191,"lidar":8643,"gnss":3541}
TOPICS={"lidar":"/rtk/livox_lidar","gnss":"/rtk/fixed"}
TRACES={"lio_imu":"imu","lio_lidar":"lidar","gnss":"gnss"}
def read(p):
    return list(map(int,p.read_text().splitlines()))
def prepare(bag,out):
    from rclpy.serialization import deserialize_message
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import NavSatFix
    dbs=list(bag.glob("*.db3"))
    assert len(dbs)==1
    with sqlite3.connect(dbs[0].resolve().as_uri()+"?mode=ro",uri=True) as db:
        for name,typ in (("lidar",CustomMsg),("gnss",NavSatFix)):
            stamps=[]
            for (raw,) in db.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name=? ORDER BY m.timestamp,m.id",(TOPICS[name],)):
                t=deserialize_message(raw,typ).header.stamp
                stamps.append(t.sec*1000000000+t.nanosec)
            assert len(stamps)==COUNTS[name],(name,len(stamps))
            (out/f"{name}_expected_ns.txt").write_text("".join(f"{t}\n" for t in stamps))
            print(name,len(stamps),flush=True)
def compare(expected,received):
    from itertools import zip_longest
    mismatch=next((dict(index=i,expected_ns=a,received_ns=b) for i,(a,b) in enumerate(zip_longest(expected,received)) if a!=b),None)
    return dict(expected_count=len(expected),received_count=len(received),first_mismatch=mismatch,pass_exact=mismatch is None)
def verify(out):
    expected={k:read(out/f"{k}_expected_ns.txt") for k in COUNTS}
    assert all(len(expected[k])==n for k,n in COUNTS.items())
    variants={}
    for v in IDS:
        d=out/v
        checks={}
        for name,kind in TRACES.items():
            try:
                checks[name]=compare(expected[kind],read(d/f"{name}_received_ns.txt"))
            except (OSError,ValueError) as e:
                checks[name]=dict(pass_exact=False,error=str(e))
        try:
            g=json.loads((d/"startup_gate.json").read_text())
            checks["startup"]=dict(pass_exact=g["ready"] and g["resumed"] and g["stable_seconds"]>=4.)
        except (OSError,ValueError,KeyError) as e:
            checks["startup"]=dict(pass_exact=False,error=str(e))
        variants[v]=checks
    summary=dict(variants=variants,all_pass=all(x["pass_exact"] for d in variants.values() for x in d.values()))
    (out/"sensor_delivery_audit.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary,indent=2))
    assert summary["all_pass"],"sensor receipt/startup gate failed"
if __name__=="__main__":
    if sys.argv[1]=="prepare":
        prepare(Path(sys.argv[2]),Path(sys.argv[3]))
    elif sys.argv[1]=="verify":
        verify(Path(sys.argv[2]))
    elif sys.argv[1]=="selftest":
        assert compare([1,2,3],[1,2,3])["pass_exact"]
        for a in ([2,3],[1,3],[1,2],[1,2,2,3],[1,3,2]):
            assert not compare([1,2,3],a)["pass_exact"]
        print("sensor receipt selftest passed")
    else:
        raise ValueError(sys.argv[1])
