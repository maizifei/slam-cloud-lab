#!/usr/bin/env python3
"""R2-only replay transport: reliable IMU and exact callback receipt trace."""
import sys
from pathlib import Path

def edit(path, replacements):
    s=path.read_text()
    for old,new in replacements:
        assert s.count(old)==1, (path, old)
        s=s.replace(old,new,1)
    path.write_text(s)

hf=Path(sys.argv[1])/'ros2/holistic_fusion_ros2/src/lib/HolisticFusionRos2.cpp'
anchor='void HolisticFusionRos2::imuCallback(const sensor_msgs::msg::Imu::SharedPtr imuMsgPtr) {'
edit(hf,[
    ('rclcpp::QoS(ROS_QUEUE_SIZE).best_effort(),','rclcpp::QoS(512).reliable(),'),
    (anchor,anchor+'''
  // Record exactly the delivered header stamps, before any HF processing.
  // Buffered output avoids a per-message flush during graph initialization.
  static std::ofstream receipt([]() -> const char* {
    const char* path = std::getenv("HF_E2CR2_IMU_TRACE");
    if (!path) throw std::runtime_error("missing R2 IMU receipt trace path");
    return path;
  }());
  if (!receipt) throw std::runtime_error("R2 IMU receipt trace failure");
  receipt << (static_cast<std::int64_t>(imuMsgPtr->header.stamp.sec) * 1000000000LL
              + imuMsgPtr->header.stamp.nanosec) << '\\n';
''')
])
s=hf.read_text()
hf.write_text('#include <cstdlib>\n#include <cstdint>\n#include <fstream>\n#include <stdexcept>\n'+s)
replay=Path('scripts/replay.sh')
edit(replay,[
    ('"$hf_bin" --ros-args','HF_E2CR2_IMU_TRACE="$out/imu_received_ns.txt" "$hf_bin" --ros-args'),
    ('cat "$out/topics.txt"','cat "$out/topics.txt"\ntimeout --kill-after=5s 25s ros2 topic info /livox/imu --verbose --no-daemon > "$out/imu_topic_info.txt"'),
    ('ros2 bag play "$bag" --clock --rate "$rate" --delay 2','ros2 bag play "$bag" --clock --rate "$rate" --delay 2 --qos-profile-overrides-path "$root/experiments/run13e2cr2/imu_qos.yaml"')
])
