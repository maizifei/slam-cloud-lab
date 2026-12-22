#!/usr/bin/env bash
# Run after the original native provision/ABI fingerprint, before restoring or building GTSAM.
set -eo pipefail
out="$1"
mkdir -p "$out"
dpkg-query -W -f='${Package}=${Version}\n' | LC_ALL=C sort > "$out/packages-before.txt"
# Upgrade ALL installed Jazzy packages, plus the full consumer dependency set, in a single apt transaction.
# Avoid the previous partial upgrade (rclcpp new, rcl old). No package downgrades or linker suppression.
mapfile -t ros_pkgs < <(dpkg-query -W -f='${db:Status-Abbrev} ${binary:Package}\n' 'ros-jazzy-*' | awk '$1=="ii"{print $2}' | LC_ALL=C sort -u)
test "${#ros_pkgs[@]}" -gt 20
apt-get update
apt-get install -y --no-install-recommends gh python3-scipy sudo nlohmann-json3-dev ros-jazzy-rcl ros-jazzy-rclcpp ros-jazzy-rclpy ros-jazzy-sensor-msgs ros-jazzy-nav-msgs ros-jazzy-geometry-msgs ros-jazzy-std-msgs ros-jazzy-rosgraph-msgs "${ros_pkgs[@]}" 2>&1 | tee "$out/ros-transaction.txt"
dpkg-query -W -f='${Package}=${Version}\n' | LC_ALL=C sort > "$out/packages-after.txt"
dpkg-query -W ros-jazzy-rcl ros-jazzy-rclcpp ros-jazzy-rclpy | tee "$out/ros-core-versions.txt"
ldconfig
source /opt/ros/jazzy/setup.bash
for lib in librclcpp.so librcl.so; do
  ldd -r "/opt/ros/jazzy/lib/$lib" | tee "$out/$lib.ldd.txt"
  if grep -E 'not found|undefined symbol' "$out/$lib.ldd.txt"; then echo "ROS dependency check failed"; exit 1; fi
done
nm -D /opt/ros/jazzy/lib/librclcpp.so > "$out/rclcpp-symbols.txt"
nm -D --defined-only /opt/ros/jazzy/lib/librcl.so > "$out/rcl-defined-symbols.txt"
if grep -q ' U rcl_timer_set_on_schedule_change_callback' "$out/rclcpp-symbols.txt"; then
  grep -E ' [TW] rcl_timer_set_on_schedule_change_callback$' "$out/rcl-defined-symbols.txt"
fi
cmake -S v2/map/p09b2r/ros-smoke -B /tmp/p09b2r-ros-smoke -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/ros/jazzy 2>&1 | tee "$out/smoke-configure.txt"
cmake --build /tmp/p09b2r-ros-smoke --parallel 2 2>&1 | tee "$out/smoke-build.txt"
timeout 20s /tmp/p09b2r-ros-smoke/abi_smoke | tee "$out/smoke-run.txt"
grep -q P09B2R_ROS_ABI_SMOKE_PASS "$out/smoke-run.txt"
python3 - <<'PY'
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
rclpy.init()
n=rclpy.create_node('p09b2r_python_abi_smoke')
n.create_publisher(Odometry,'abi_odom_python',1)
n.create_publisher(Imu,'abi_imu_python',1)
n.destroy_node()
rclpy.shutdown()
PY
# GTSAM is standalone C++; reuse the immediately previous exact cache ONLY when every
# pre-existing non-ROS package is unchanged (including compiler and native dependencies).
python3 - "$out" <<'PY'
import json,pathlib,sys
p=pathlib.Path(sys.argv[1])
def read(n):return dict(s.split('=',1) for s in (p/n).read_text().splitlines())
old,new=read('packages-before.txt'),read('packages-after.txt')
changed={k:[v,new.get(k)] for k,v in old.items() if not k.startswith('ros-jazzy-') and new.get(k)!=v}
(p/'abi-delta.json').write_text(json.dumps(dict(non_ros_existing_changed=changed,standalone_gtsam_cache_reuse_safe=not changed,ros_link_and_timer_pass=True),indent=2)+'\n')
print('non-ROS package changes', len(changed),'ROS link/timer passed')
PY
