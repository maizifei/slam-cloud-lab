#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source msg_ws/install/setup.bash
source fpv2-install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
export ROS_LOG_DIR="$PWD/evidence/fpv2-c3bb-r/replay/ros-log"
out="$PWD/evidence/fpv2-c3bb-r/replay"
view="$PWD/candidate-work/view"
norm="$PWD/evidence/fpv2-c3bb-r/normalization"
sha256sum -c evidence/fpv2-c3bb-r/build/binary-sha256.txt
python3 v2/data/fpv2/replay_reliable.py prepare --view "$view" --normalization "$norm" --source consumer-source --out "$out"
i=70
for policy in legacy_last_start max_start max_end; do
  export ROS_DOMAIN_ID=$i
  i=$((i+1))
  d="$out/$policy"
  export FPV2_DELIVERY_DIR="$d"
  # Independent graphs and processes, one fixed source and input.
  "$PWD/fpv2-install/super_lio/lib/super_lio/super_lio_node" --ros-args --params-file "$d/super_lio.yaml" -p use_sim_time:=true >"$d/lio.log" 2>&1 &
  lio=$!
  python3 v2/data/fpv2/record_pose.py "$d" >"$d/recorder.log" 2>&1 &
  rec=$!
  trap 'kill -INT "$lio" "$rec" 2>/dev/null || true' EXIT
  pre=false; post=false; replay_exit=125; elapsed_ns=0
  if python3 v2/runner/graph_barrier.py --kind pointcloud --lidar /os_cloud_node/points --imu /os_cloud_node/imu/data_raw --out "$d/startup_gate.json" >"$d/barrier.log" 2>&1 && kill -0 "$lio" "$rec" 2>/dev/null; then
    pre=true
    replay_exit=0
    start_ns=$(date +%s%N)
    timeout --signal=INT --kill-after=10s 140s ros2 bag play "$view/sensors" --clock --rate 1.0 --delay 3 --qos-profile-overrides-path "$out/sensor_qos.yaml" --disable-keyboard-controls --topics /os_cloud_node/points /os_cloud_node/imu/data_raw >"$d/bag.log" 2>&1 || replay_exit=$?
    end_ns=$(date +%s%N)
    elapsed_ns=$((end_ns-start_ns))
    printf '%s\n' "$elapsed_ns" > "$d/playback_elapsed_ns.txt"
    sleep 5
    if kill -0 "$lio" "$rec" 2>/dev/null; then post=true; fi
  fi
  kill -INT "$lio" "$rec" 2>/dev/null || true
  for j in $(seq 1 30); do
    if ! kill -0 "$lio" 2>/dev/null && ! kill -0 "$rec" 2>/dev/null; then break; fi
    sleep 1
  done
  kill -TERM "$lio" "$rec" 2>/dev/null || true
  sleep 2
  kill -KILL "$lio" "$rec" 2>/dev/null || true
  wait "$lio" || true
  wait "$rec" || true
  trap - EXIT
  printf '{"pre_replay_live":%s,"post_replay_live":%s,"replay_exit":%s,"playback_elapsed_ns":%s}\n' "$pre" "$post" "$replay_exit" "$elapsed_ns" >"$d/runtime.json"
done
sha256sum -c evidence/fpv2-c3bb-r/build/binary-sha256.txt
python3 v2/data/fpv2/replay_reliable.py evaluate --view "$view" --normalization "$norm" --source consumer-source --out "$out"
