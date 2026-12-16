"""Fingerprint logical ROS messages, independent of SQLite page layout.
Original E1 did not record logical fingerprint, so do not reuse any SG1 replay.
"""
import hashlib,json,sqlite3,struct,sys
from pathlib import Path

def fingerprint(db):
    h=hashlib.sha256();h.update(b"rosbag2-logical-v1\0")
    counts={};last={};first={}
    def blob(x):
        h.update(struct.pack(">Q",len(x)));h.update(x)
    with sqlite3.connect(f"file:{db.resolve()}?mode=ro",uri=True) as c:
        topics=c.execute("SELECT id,name,type,serialization_format FROM topics ORDER BY name").fetchall()
        for _,name,typ,fmt in topics:
            for x in (name,typ,fmt):blob(x.encode())
        ids={i:n for i,n,_,_ in topics}
        for topic_id,ts,data in c.execute("SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id"):
            name=ids[topic_id];blob(name.encode());h.update(struct.pack(">q",ts));blob(data)
            counts[name]=counts.get(name,0)+1;first.setdefault(name,ts);last[name]=ts
    return {"algorithm":"rosbag2-logical-v1","sha256":h.hexdigest(),"topics":{n:{"count":v,"first_record_ns":first[n],"last_record_ns":last[n]} for n,v in counts.items()}}

def main():
    bag,a,b=map(Path,sys.argv[1:])
    for f in ("dataset_manifest.txt","dataset.sha256","conversion.json","native_rate_audit.json","converted-metadata.yaml"):
        assert (a/f).read_bytes()==(b/f).read_bytes(),f"Prior source or conversion audit differs: {f}"
    m=json.loads((b/"run13e1_sequence.json").read_text())
    assert m["sequence"]=="stadtgarten_seq1" and not m["all_integrity_pass"]
    dbs=list(bag.glob("*.db3"));assert len(dbs)==1
    d=fingerprint(dbs[0]);cv=json.loads((a/"conversion.json").read_text())
    mapping={"/livox/lidar":"/rtk/livox_lidar","/livox/imu":"/livox/imu","/gnss/fix":"/rtk/fixed"}
    assert {n:x["count"] for n,x in d["topics"].items()}=={mapping[n]:v for n,v in cv["written"].items()}
    old_files=(b/"converted_hashes.txt").read_text()
    (a/"input_identity.json").write_text(json.dumps({"previous_run":49515315198,"prior_file_hashes":old_files,"raw_and_conversion_audit_equal":True,"prior_logical_fingerprint_available":False,"reused_sg1_conditions":[],"new_logical_fingerprint":d},indent=2))
    print(json.dumps(d,indent=2))
if __name__=="__main__":main()
