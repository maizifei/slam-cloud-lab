#!/usr/bin/env python3
"""Run15-A: read-only public ROS1 bag provenance and connection inventory."""
import argparse
import hashlib
import json
import re
import subprocess
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

ROLES = {
    "imu": r"imu",
    "lidar_odom": r"(open3d|lidar|lio|compslam|laser).*(odom|pose)|(odom|pose).*(open3d|lidar|lio|compslam)",
    "leg_odom": r"state_estimator.*(odom|pose|state)|legged.*(odom|pose|state)",
    "gnss": r"gnss|gps|navsat|rtk",
    "reference_candidate": r"mocap|vicon|optitrack|ground.?truth|leica|qualisys|motion.?capture|vrpn",
    "transforms": r"^/tf(_static)?$",
}
DEFAULT_INPUTS = {
    "imu": ("/sensors/imu", "sensor_msgs/msg/Imu"),
    "lidar_odom": ("/open3d_slam/scan2map_odometry", "nav_msgs/msg/Odometry"),
    "leg_odom": ("/state_estimator/odometry", "nav_msgs/msg/Odometry"),
    "leg_pose": ("/state_estimator/pose_in_odom", "geometry_msgs/msg/PoseWithCovarianceStamped"),
}
STORE = get_typestore(Stores.ROS1_NOETIC)

def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()

def inspect(path, file):
    with path.open("rb") as f:
        assert f.read(13) == b"#ROSBAG V2.0\n", f"Not a ROS1 bag: {path}"
    info = {"source": file, "observed_bytes": path.stat().st_size, "sha256": sha256(path)}
    with Reader(path) as reader:
        info.update(start_ns=reader.start_time, end_ns=reader.end_time,
                    duration_sec=reader.duration / 1e9, message_count=reader.message_count)
        topics = []
        for c in reader.connections:
            roles = [k for k, pat in ROLES.items() if re.search(pat, c.topic, re.I)]
            item = {"topic": c.topic, "type": c.msgtype, "count": c.msgcount,
                    "roles_candidate": roles, "connection_id": c.id}
            # A first header sample is diagnostic, not a proof of timestamp sync or frame consistency.
            if roles and c.msgtype in STORE.types and c.msgcount:
                try:
                    _, t, raw = next(reader.messages(connections=[c]))
                    msg = STORE.deserialize_ros1(raw, c.msgtype)
                    item["first_record_ns"] = t
                    header = getattr(msg, "header", None)
                    if header is not None:
                        item["first_header_ns"] = int(header.stamp.sec) * 10**9 + int(header.stamp.nanosec)
                        item["first_frame_id"] = header.frame_id
                    if hasattr(msg, "child_frame_id"):
                        item["first_child_frame_id"] = msg.child_frame_id
                    if c.topic in ("/tf", "/tf_static"):
                        item["first_tf_pairs"] = [[x.header.frame_id, x.child_frame_id] for x in msg.transforms]
                except Exception as exc:
                    item["sample_error"] = repr(exc)
            topics.append(item)
        info["topics"] = sorted(topics, key=lambda t: (t["topic"], t["type"], t["connection_id"]))
    return info

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--manifest", type=Path, required=True)
    p.add_argument("--case", required=True)
    p.add_argument("--data", type=Path, required=True)
    p.add_argument("--evidence", type=Path, required=True)
    a = p.parse_args()
    m = json.loads(a.manifest.read_text())
    case = next(c for c in m["cases"] if c["id"] == a.case)
    a.data.mkdir(parents=True, exist_ok=True)
    a.evidence.mkdir(parents=True, exist_ok=True)
    out = {"case": case, "bags": [], "status": "incomplete", "errors": []}
    target = a.evidence / "inventory.json"
    def save():
        target.write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n")
    save()
    for f in case["files"]:
        path = a.data / f["name"]
        try:
            if not path.exists() or path.stat().st_size != f["size_bytes"]:
                for attempt in range(2):
                    path.unlink(missing_ok=True)
                    try:
                        subprocess.run(["gdown", f["id"], "-O", str(path)], check=True, timeout=1800)
                        if path.stat().st_size != f["size_bytes"]:
                            raise ValueError(f"Size mismatch for {path}: {path.stat().st_size} != {f['size_bytes']}")
                        break
                    except Exception:
                        if attempt == 1:
                            raise
            assert path.stat().st_size == f["size_bytes"]
            out["bags"].append(inspect(path, f))
        except Exception as exc:
            out["errors"].append({"file": f["name"], "error": repr(exc)})
        finally:
            save()
    if out["errors"] or len(out["bags"]) != len(case["files"]) or not out["bags"]:
        out["status"] = "data_inventory_failed"
        save()
        raise SystemExit("Data inventory gate failed; inspect inventory.json")
    topics = [x for b in out["bags"] for x in b["topics"]]
    out["official_default_inputs"] = {
        role: {"topic": name, "type": typ, "count": sum(int(t["count"]) for t in topics
                if t["topic"] == name and t["type"] == typ)}
        for role, (name, typ) in DEFAULT_INPUTS.items()
    }
    out["reference_candidates"] = sorted({t["topic"] for t in topics
        if "reference_candidate" in t["roles_candidate"]})
    out["common_record_interval_seconds"] = max(0, min(b["end_ns"] for b in out["bags"]) -
                                                 max(b["start_ns"] for b in out["bags"])) / 1e9
    out["status"] = "inventory_complete"
    # Readiness for replay is a separate gate: missing precomputed LIO or reference requires investigation.
    out["replay_readiness_for_review"] = {
        "all_three_default_inputs_present": all(out["official_default_inputs"][r]["count"] > 0
                                               for r in ("imu", "lidar_odom", "leg_odom")),
        "reference_candidate_present": bool(out["reference_candidates"]),
        "positive_common_record_interval": out["common_record_interval_seconds"] > 0
    }
    save()
    print(json.dumps({k: out[k] for k in ("status", "official_default_inputs", "reference_candidates",
                                           "common_record_interval_seconds", "replay_readiness_for_review")}, indent=2))

if __name__ == "__main__":
    main()
