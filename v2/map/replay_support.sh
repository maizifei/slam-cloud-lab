#!/usr/bin/env bash
set -euo pipefail
root="$(realpath "$1")";out="$(realpath evidence/v2-map-split-a2a)"
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node"
[[ "$bin" == */map-diag-install/*/lib/super_lio/super_lio_node ]]
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=81 MAP_DIAG_RELIABLE=1 MAP_DIAG_RECEIPT_DIR="$root" MAP_SPLIT_PACKET=1 HF_GRAVITY_MODE=baseline HF_LIO_STATE_FILE="$root/lio_filter_state.csv"
unset ROS_LOCALHOST_ONLY
cd "$root"
# Local LIO process cannot see evaluator reference and has cwd outside the prior-map path.
"$bin" --ros-args --params-file "$out/mapping.yaml" -p use_sim_time:=true > lio.log 2>&1 &
lio=$!
python3 ../benchmark-control/v2/map/capture_support.py "$root" > recorder.log 2>&1 &
rec=$!
trap 'kill -INT "$lio" "$rec" 2>/dev/null || true' EXIT
python3 ../benchmark-control/v2/runner/graph_barrier.py --kind livox --imu /livox/imu --lidar /rtk/livox_lidar --out "$root/qualification.json" > graph.log 2>&1
test -f recorder.ready
kill -0 "$lio" "$rec"
timeout --kill-after=15s 150s ros2 bag play ../runner-input/sensors --clock --rate 1.0 --delay 3 --playback-duration 60 --disable-keyboard-controls --qos-profile-overrides-path "$out/sensor_qos.yaml" --topics /rtk/livox_lidar /livox/imu > play.log 2>&1
sleep 5
kill -0 "$lio" "$rec"
kill -INT "$lio" "$rec"
for i in $(seq 1 30); do if ! kill -0 "$lio" 2>/dev/null && ! kill -0 "$rec" 2>/dev/null; then break; fi; sleep 1; done
if kill -0 "$lio" 2>/dev/null || kill -0 "$rec" 2>/dev/null; then kill -KILL "$lio" "$rec" 2>/dev/null || true; exit 1; fi
wait "$lio" || true;wait "$rec" || true
test -s packets.txt;test -s local.txt
trap - EXIT
