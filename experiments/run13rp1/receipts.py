#!/usr/bin/env python3
"""Sequence-generalized exact callback audit; never assume SG2 counts."""
import hashlib,itertools,json,sqlite3,struct,sys
from pathlib import Path
IDS=("C00","C10","C01","C11")
TOPICS={
    "imu":("/livox/imu","sensor_msgs/msg/Imu","/livox/imu"),
    "lidar":("/rtk/livox_lidar","livox_ros_driver2/msg/CustomMsg","/livox/lidar"),
    "gnss":("/rtk/fixed","sensor_msgs/msg/NavSatFix","/gnss/fix"),
}
TRACES={"imu":"imu","lio_imu":"imu","lio_lidar":"lidar","gnss":"gnss"}
def read(p):return [int(x) for x in p.read_text().splitlines()]
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def header(b):
    assert len(b)==12 and b[:2] in (b"\x00\x00",b"\x00\x01"),"unsupported CDR header"
    sec,ns=struct.unpack_from("<iI" if b[1]==1 else ">iI",b,4)
    assert 0<=ns<10**9 and sec>0
    return sec*10**9+ns
def compare(e,a):
    mismatch=next((dict(index=i,expected_ns=x,received_ns=y) for i,(x,y) in enumerate(itertools.zip_longest(e,a)) if x!=y),None)
    monotonic=all(x<y for x,y in zip(a,a[1:]))
    return dict(expected=len(e),received=len(a),first_mismatch=mismatch,monotonic=monotonic,pass_exact=bool(e) and mismatch is None and monotonic)
def prepare(bag,out,conversion):
    out.mkdir(parents=True,exist_ok=True)
    conv=json.loads(conversion.read_text());paths=list(bag.glob("*.db3"));assert len(paths)==1
    expected={}
    with sqlite3.connect(paths[0].resolve().as_uri()+"?mode=ro&immutable=1",uri=True) as db:
        topics={n:(i,t) for i,n,t in db.execute("SELECT id,name,type FROM topics")}
        for key,(name,typ,orig) in TOPICS.items():
            tid,t=topics[name];assert t==typ,(name,t)
            stamps=[header(x) for (x,) in db.execute("SELECT substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY timestamp,id",(tid,))]
            assert len(stamps)==conv["written"][orig] and len(stamps)>0,(name,len(stamps),conv["written"][orig])
            assert all(x<y for x,y in zip(stamps,stamps[1:])),name
            p=out/f"{key}_expected_ns.txt";p.write_text("".join(f"{v}\n" for v in stamps))
            expected[key]=dict(count=len(stamps),sha256=digest(p))
    (out/"expected_receipt_manifest.json").write_text(json.dumps(expected,indent=2)+"\n");print(expected)
def verify(out):
    manifest=json.loads((out/"expected_receipt_manifest.json").read_text())
    expected={}
    for k in TOPICS:
        f=out/f"{k}_expected_ns.txt";e=read(f)
        assert len(e)==manifest[k]["count"] and digest(f)==manifest[k]["sha256"];expected[k]=e
    variants={}
    for v in IDS:
        d=out/v;checks={}
        for name,kind in TRACES.items():
            try:checks[name]=compare(expected[kind],read(d/f"{name}_received_ns.txt"))
            except (OSError,ValueError) as e:checks[name]=dict(pass_exact=False,error=str(e))
        try:
            g=json.loads((d/"startup_gate.json").read_text())
            checks["startup"]=dict(pass_exact=g["ready"] and g["resumed"] and g["stable_seconds"]>=4.)
        except (OSError,ValueError,KeyError) as e:checks["startup"]=dict(pass_exact=False,error=str(e))
        variants[v]=checks
    s=dict(expected=manifest,variants=variants,all_pass=all(x["pass_exact"] for v in variants.values() for x in v.values()))
    (out/"sensor_delivery_audit.json").write_text(json.dumps(s,indent=2)+"\n");print(json.dumps(s,indent=2))
    if not s["all_pass"]:raise SystemExit(2)
def selftest():
    assert header(b"\0\1\0\0"+struct.pack("<iI",123,456))==123000000456
    assert header(b"\0\0\0\0"+struct.pack(">iI",123,456))==123000000456
    assert compare([1,2,3],[1,2,3])["pass_exact"]
    for x in ([1,3],[2,1,3],[1,2,2,3],[1,2,3,4]):assert not compare([1,2,3],x)["pass_exact"]
    print("exact receipt audit self-test PASS")
if __name__=="__main__":
    mode=sys.argv[1]
    if mode=="selftest":selftest()
    elif mode=="prepare":prepare(*map(Path,sys.argv[2:]))
    elif mode=="verify":verify(Path(sys.argv[2]))
    else:raise ValueError(mode)
