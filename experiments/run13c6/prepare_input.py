"""Dispatch only to a previously validated LiDAR decoder based on bag metadata.
Do not infer sensor timestamps from GT or select decoder by fusion accuracy.
PC2 uses the full-stream native timing audit from C-R4. CustomMsg uses its
native offset_time/timebase, without rescaling or synthesizing fields.
"""
import json
import os
from pathlib import Path
import subprocess
import sys

from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

E = Path("evidence/run13c6")
E.mkdir(parents=True, exist_ok=True)
D = Path("msn_data/msn-de-campus/extracted") / os.environ["MSN_SEQUENCE"]
bags = list(D.glob("*.bag"))
assert len(bags) == 1
with AnyReader(bags, default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
    topics = [{"topic": c.topic, "type": c.msgtype, "count": c.msgcount} for c in reader.connections]
    (E / "raw_topics.json").write_text(json.dumps(topics, indent=2))
    duration = (reader.end_time - reader.start_time) / 1e9
    custom = [x for x in topics if x["topic"] == "/livox/lidar" and x["type"].endswith("/msg/CustomMsg") and "livox" in x["type"] and x["count"] > 0]
    pc2 = [x for x in topics if x["topic"] == "/livox/pointcloud2" and x["type"] == "sensor_msgs/msg/PointCloud2" and x["count"] > 0]
    assert bool(custom) != bool(pc2), "ambiguous or unsupported native LiDAR topic/type"
    chosen = custom or pc2
    expected = sum(x["count"] for x in chosen)
    assert 8 <= expected / duration <= 12, "unexpected LiDAR rate"
    imu_count = sum(x["count"] for x in topics if x["topic"] == "/livox/imu" and x["type"] == "sensor_msgs/msg/Imu")
    assert imu_count >= 100*duration
    assert any(x["topic"] == "/byh_uav/ZEDF9P" and x["count"] > 0 for x in topics)
    decoder = "experiments/run13c/prepare.py" if custom else "experiments/run13c_r4/prepare.py"
    diagnostic = {"decoder": decoder, "chosen": chosen, "bag_duration_s": duration, "expected_lidar": expected, "expected_imu": imu_count}
    (E / "decoder_selection.json").write_text(json.dumps(diagnostic, indent=2))
subprocess.run([sys.executable, decoder], check=True)
a = json.loads(Path("evidence/run13b/input_audit.json").read_text())
assert a["written"]["/livox/lidar"] >= .998*expected, "converted LiDAR coverage failed"
assert a["written"]["/livox/imu"] >= .998*imu_count, "converted IMU coverage failed"
assert a["fixed_input_coverage"] >= .90
diagnostic["written"] = a["written"]
diagnostic["fixed_input_coverage"] = a["fixed_input_coverage"]
(E / "decoder_selection.json").write_text(json.dumps(diagnostic, indent=2))
