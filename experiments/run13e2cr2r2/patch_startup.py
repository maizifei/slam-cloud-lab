#!/usr/bin/env python3
"""R2-R2 replay-only changes; apply after R2 transport patch."""
import sys
from pathlib import Path
def edit(p,old,new):
    s=p.read_text()
    assert s.count(old)==1,(str(p),old,s.count(old))
    p.write_text(s.replace(old,new,1))
def trace(name,stamp):
    return f'''
      static std::ofstream receipt([]() -> std::string {{
        const char* dir=std::getenv("HF_E2CR2R2_TRACE_DIR");
        if (!dir) throw std::runtime_error("missing R2R2 trace directory");
        return std::string(dir)+"/{name}";
      }}());
      if (!receipt) throw std::runtime_error("R2R2 receipt trace failed");
      receipt << (static_cast<std::int64_t>({stamp}.sec)*1000000000LL
                  + {stamp}.nanosec) << '\\n';
'''
def includes(p):
    p.write_text("#include <cstdlib>\n#include <cstdint>\n#include <fstream>\n#include <string>\n#include <stdexcept>\n"+p.read_text())
lio=Path(sys.argv[1])/"src/super_lio/src/ros/ROSWrapper.cpp"
for name,depth in (("imu",500),("lidar",20)):
    anchor=f"auto {name}_qos = rclcpp::QoS(rclcpp::KeepLast({depth}))"
    s=lio.read_text()
    assert s.count(anchor)==1
    i=s.index(anchor); j=s.index(".durability_volatile();",i)
    old=s[i:j]
    assert old.count(".best_effort()")==1
    edit(lio,old,old.replace(".best_effort()",".reliable()"))
for sig,file in (
    ("void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){","lio_imu_received_ns.txt"),
    ("void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){","lio_lidar_received_ns.txt")):
    edit(lio,sig,sig+trace(file,"msg->header.stamp"))
includes(lio)
adapter=Path("adapter/rtk_hf_adapter/src/estimator.cpp")
for name,typ,topic in (("odom","Odom","/lio/odom"),("gnss","Fix","/rtk/fixed")):
    anchor=f'{name}_sub_=create_subscription<{typ}>("{topic}",rclcpp::QoS(100).best_effort(),[this]({typ}::ConstSharedPtr m){{'
    edit(adapter,anchor,anchor.replace(".best_effort()",".reliable()")+
         (trace("gnss_received_ns.txt","m->header.stamp") if name=="gnss" else ""))
includes(adapter)
replay=Path("scripts/replay.sh")
edit(replay,"export ROS_DOMAIN_ID=42",'''case "$(basename "$out")" in C00) export ROS_DOMAIN_ID=42;; C10) export ROS_DOMAIN_ID=43;; C01) export ROS_DOMAIN_ID=44;; C11) export ROS_DOMAIN_ID=45;; *) echo "unexpected R2R2 case"; exit 1;; esac
export HF_E2CR2R2_TRACE_DIR="$out"''')
edit(replay,'local p i failed=0','''local p i failed=0
    if [[ -n "@D@{player:-}" ]]; then
        kill -TERM "$player" 2>/dev/null || true
        wait "$player" 2>/dev/null || true
        player=""
    fi'''.replace("@D@",chr(36)))
old='timeout --signal=TERM --kill-after=15s "@D@{limit}s" ros2 bag play "$bag" --clock --rate "$rate" --delay 2 --qos-profile-overrides-path "$root/experiments/run13e2cr2/imu_qos.yaml" > "$out/play.log" 2>&1'.replace("@D@",chr(36))
new='''timeout --signal=TERM --kill-after=15s "@D@{limit}s" ros2 bag play "$bag" --clock --rate "$rate" --start-paused --disable-keyboard-controls --wait-for-all-acked 5000 --qos-profile-overrides-path "$root/experiments/run13e2cr2r2/sensor_qos.yaml" > "$out/play.log" 2>&1 &
player=$!
timeout --kill-after=5s 110s python3 "$root/experiments/run13e2cr2r2/start_gate.py" "$out/startup_gate.json"
kill -0 "$lio" "$hf" "$player"
wait "$player"
player=""'''.replace("@D@",chr(36))
edit(replay,old,new)
