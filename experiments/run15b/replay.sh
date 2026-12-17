#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /holistic_fusion_prebuilt/holistic_fusion/devel/setup.bash
mode="$1"; out="/evidence/$mode"
mkdir -p "$out/logging" "$out/roslogs"
export ROS_LOG_DIR="$out/roslogs"
rec=; launch=; static=; core=
cleanup() {
  for p in "$rec" "$launch" "$static" "$core"; do
    if [ -n "$p" ]; then kill -INT "$p" 2>/dev/null || true; fi
  done
  sleep 1
  for p in "$rec" "$launch" "$static" "$core"; do
    if [ -n "$p" ]; then kill -TERM "$p" 2>/dev/null || true; fi
  done
}
trap cleanup EXIT
roscore >"$out/roscore.log" 2>&1 & core=$!
for i in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep .5; done
rosparam set /use_sim_time true
urdf="$(rospack find anymal_estimator_graph)/config/dumped_params_d/2023-01-13-16-27-14_anymal-d020-lpc_mission.yaml"
python3 /run15b/static_frames.py "$urdf" "$out/static_frames.json" "$out/stop_bootstrap_clock" >"$out/static.log" 2>&1 & static=$!
for i in $(seq 1 30); do [ -s "$out/static_frames.json" ] && break; kill -0 "$static"; sleep .2; done
test -s "$out/static_frames.json"
roslaunch anymal_estimator_graph anymal_estimator_graph.launch use_sim_time:=true using_gnss_unary:=false using_lio_unary:=true using_lio_between:=false using_legged_between:=false using_legged_velocity_unary:=true using_legged_kinematics:=false lidar_odometry_topic_name:=/compslam_lio/odometry logging_dir_location:="$out/logging" >"$out/hf.log" 2>&1 & launch=$!
ready=0
for i in $(seq 1 40); do
  kill -0 "$launch"
  if python3 - <<'PY_CHECK'
import rosgraph
_,subs,_=rosgraph.Master('/run15b_check').getSystemState()
d=dict(subs)
assert all('/anymal_estimator_node' in d.get(t,[]) for t in ['/sensors/imu','/compslam_lio/odometry','/state_estimator/odometry'])
PY_CHECK
  then ready=1; break; fi
  sleep .4
done
test "$ready" = 1
rosparam dump "$out/params.yaml" /anymal_estimator_node
rosnode info /anymal_estimator_node >"$out/node-info.txt"
rosbag record -O "$out/replay.bag" /sensors/imu /compslam_lio/odometry /state_estimator/odometry /holistic_fusion/est_odometry_odom_imu /holistic_fusion/est_odometry_world_imu /holistic_fusion/opt_odometry_world_imu /holistic_fusion/accel_bias /holistic_fusion/gyro_bias /holistic_fusion/est_world_pos_variance /holistic_fusion/est_world_rot_variance /holistic_fusion/added_imu_meas /tf_static >"$out/record.log" 2>&1 & rec=$!
sleep 2
touch "$out/stop_bootstrap_clock"
duration=""; if [ "$mode" = smoke ]; then duration="--duration=15"; fi
timeout 100 rosbag play --clock --rate=1 --delay=2 $duration /data/*.bag --topics /sensors/imu /compslam_lio/odometry /state_estimator/odometry >"$out/play.log" 2>&1
sleep 2
kill -INT "$rec"
for i in $(seq 1 50); do kill -0 "$rec" 2>/dev/null || break; sleep .2; done
kill -0 "$rec" 2>/dev/null && kill -TERM "$rec" || true
wait "$rec" || true; rec=
test -s "$out/replay.bag"
rosbag info --yaml "$out/replay.bag" >"$out/recorded_bag.yaml"
python3 /run15b/metrics.py "$out" "$mode" | tee "$out/metrics.log"
