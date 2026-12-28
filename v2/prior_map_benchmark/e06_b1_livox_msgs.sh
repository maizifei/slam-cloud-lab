#!/usr/bin/env bash
set -euo pipefail
src=$1
dst=$2
evidence=$3
mkdir -p "$dst/msg" "$evidence"
for name in CustomMsg CustomPoint; do
  cp "$src/msg/$name.msg" "$dst/msg/"
  cmp "$src/msg/$name.msg" "$dst/msg/$name.msg"
done
(cd "$dst" && sha256sum msg/*.msg) > "$evidence/livox-msg-sha256.txt"
cat > "$dst/CMakeLists.txt" <<'CMAKE'
cmake_minimum_required(VERSION 3.8)
project(livox_ros_driver2)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/CustomPoint.msg" "msg/CustomMsg.msg" DEPENDENCIES std_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
CMAKE
cat > "$dst/package.xml" <<'XML'
<?xml version="1.0"?>
<package format="3">
  <name>livox_ros_driver2</name>
  <version>0.0.0</version>
  <description>Offline benchmark message-only shim, exact upstream message definitions</description>
  <maintainer email="benchmark@example.invalid">Benchmark</maintainer>
  <license>MIT</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <build_depend>rosidl_default_generators</build_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <depend>std_msgs</depend>
  <depend>builtin_interfaces</depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
  <export><build_type>ament_cmake</build_type></export>
</package>
XML
cp "$dst/CMakeLists.txt" "$evidence/livox-shim-CMakeLists.txt"
cp "$dst/package.xml" "$evidence/livox-shim-package.xml"
