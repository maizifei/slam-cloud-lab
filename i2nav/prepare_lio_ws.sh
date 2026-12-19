#!/usr/bin/env bash
# Build pinned upstream Super-LIO and real Livox ROS2 interfaces only.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
mkdir -p evidence07 lio_ws/src
apt-get update
apt-get install -y --no-install-recommends \
  ca-certificates curl git zstd build-essential cmake libeigen3-dev libpcl-dev \
  libgoogle-glog-dev libgflags-dev libtbb-dev libboost-all-dev \
  python3-colcon-common-extensions python3-numpy python3-yaml \
  ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-visualization-msgs \
  ros-jazzy-rosbag2-storage-default-plugins ros-jazzy-rosbag2-py \
  ros-jazzy-rosbag2-transport ros-jazzy-rosidl-default-generators \
  ros-jazzy-rosidl-default-runtime ros-jazzy-ros2bag ros-jazzy-rosidl-runtime-py
revision=c13c5de2b7c714f1a7242fb9867d41a9ead53c74
livox=21445540f0d100dc86a7e6df312dd70bbdb4afdf
git init lio_ws/src/upstream
git -C lio_ws/src/upstream remote add origin https://github.com/Liansheng-Wang/Super-LIO.git
git -C lio_ws/src/upstream fetch --depth 1 origin "$revision"
git -C lio_ws/src/upstream checkout --detach FETCH_HEAD
test "$(git -C lio_ws/src/upstream rev-parse HEAD)" = "$revision"
pkg=lio_ws/src/livox_ros_driver2
mkdir -p "$pkg/msg"
for name in CustomPoint CustomMsg; do
  curl --fail --retry 3 -L "https://raw.githubusercontent.com/Livox-SDK/livox_ros_driver2/$livox/msg/$name.msg" -o "$pkg/msg/$name.msg"
done
cat > "$pkg/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.0</version>
  <description>Pinned upstream Livox interfaces only</description>
  <maintainer email="noreply@example.com">slam-cloud-lab</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <depend>std_msgs</depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cat > "$pkg/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(livox_ros_driver2 "msg/CustomPoint.msg" "msg/CustomMsg.msg" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
{ echo "super_lio=$revision"; echo "livox=$livox"; sha256sum "$pkg"/msg/*.msg; } | tee evidence07/source-revisions.txt
# Cache recipe includes compiler, actual installed package versions, and source+build script.
fingerprint=$({ cat evidence07/source-revisions.txt; uname -m; c++ --version; dpkg-query -W -f='${Package}=${Version}\n' | sort; sha256sum i2nav/prepare_lio_ws.sh; } | sha256sum | cut -d' ' -f1)
echo "key=i2nav-super-lio-v1-$fingerprint" >> "$GITHUB_OUTPUT"
colcon list --base-paths lio_ws/src | tee evidence07/packages.txt
