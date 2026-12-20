#!/usr/bin/env bash
# Only the ROS wire format from the pinned Livox message schema, no SDK or fusion code.
set -euo pipefail
mkdir -p msg_ws/src/livox_ros_driver2/msg
p=msg_ws/src/livox_ros_driver2
cat > "$p/msg/CustomPoint.msg" <<'EOF'
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
EOF
cat > "$p/msg/CustomMsg.msg" <<'EOF'
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8 lidar_id
uint8[3] rsvd
livox_ros_driver2/CustomPoint[] points
EOF
cat > "$p/package.xml" <<'EOF'
<?xml version="1.0"?>
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.0</version><description>Data conversion message-only interface</description>
  <maintainer email="data@example.invalid">data</maintainer><license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <depend>std_msgs</depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
</package>
EOF
cat > "$p/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/CustomPoint.msg" "msg/CustomMsg.msg" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
EOF
set +u
source /opt/ros/jazzy/setup.bash
set -u
(cd msg_ws && colcon build --packages-select livox_ros_driver2 --event-handlers console_direct+)
