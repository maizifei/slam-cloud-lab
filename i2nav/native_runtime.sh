#!/usr/bin/env bash
set -eo pipefail
mkdir -p report_native
source /opt/ros/jazzy/setup.bash
apt-get update
apt-get install -y --no-install-recommends \
  curl ca-certificates build-essential cmake python3-colcon-common-extensions python3-numpy \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  ros-jazzy-rosbag2-py ros-jazzy-rosbag2-storage-default-plugins ros-jazzy-rosbag2-transport \
  ros-jazzy-ros2bag ros-jazzy-rosidl-runtime-py
# Build only the genuine upstream interfaces: no hardware SDK, no driver node.
revision=21445540f0d100dc86a7e6df312dd70bbdb4afdf
pkg=/tmp/i2nav_native_ws/src/livox_ros_driver2
mkdir -p "$pkg/msg"
for name in CustomPoint CustomMsg; do
  curl --fail --retry 3 -L "https://raw.githubusercontent.com/Livox-SDK/livox_ros_driver2/$revision/msg/$name.msg" -o "$pkg/msg/$name.msg"
done
{ echo "$revision"; sha256sum "$pkg"/msg/*.msg; } > report_native/livox-interface-revision.txt
cat > "$pkg/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.0</version>
  <description>Exact upstream Livox interfaces only for offline replay verification</description>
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
(
  cd /tmp/i2nav_native_ws
  colcon list
  colcon list | grep -E 'livox_ros_driver2.*\(ros\.ament_cmake\)'
  colcon build --packages-select livox_ros_driver2 --executor sequential --cmake-args -DBUILD_TESTING=OFF
) 2>&1 | tee report_native/interface_build.log
source /tmp/i2nav_native_ws/install/setup.bash
test -f /tmp/i2nav_native_ws/install/livox_ros_driver2/share/ament_index/resource_index/packages/livox_ros_driver2
ros2 pkg prefix livox_ros_driver2 | tee report_native/interface-prefix.txt
python3 -c 'from livox_ros_driver2.msg import CustomMsg; print(CustomMsg.__module__)'
ros2 interface show livox_ros_driver2/msg/CustomMsg | tee report_native/CustomMsg.txt
ros2 bag info i2nav_ready/bag | tee report_native/bag-info.txt
export ROS_DOMAIN_ID=62
export ROS_LOCALHOST_ONLY=1
python3 i2nav/native_check.py
