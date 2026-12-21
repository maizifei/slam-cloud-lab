#!/usr/bin/env bash
# Only standalone native relocation. No GNSS, HF, C comparison trajectory or reference.
set -euo pipefail
out="$(realpath "$1")"
bag="$(realpath runner-input/sensors)"
cfg="$(realpath map-input/localization.yaml)"
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/relocation_node"
export ROS_DOMAIN_ID=69 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
lio="";rec=""
cleanup() {
  for pid in "$lio" "$rec"; do
    [[ -z "$pid" ]] || kill -TERM "$pid" 2>/dev/null || true
  done
  for pid in "$lio" "$rec"; do
    if [[ -n "$pid" ]]; then
      for i in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
      kill -KILL "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
HF_GRAVITY_MODE=baseline HF_LIO_STATE_FILE="$out/lio_filter_state.csv" "$bin" --ros-args --params-file "$cfg" -p use_sim_time:=true > "$out/localization.log" 2>&1 &
lio=$!
python3 experiments/run14b/record_pose.py "$out" > "$out/recorder.log" 2>&1 &
rec=$!
# Explicit subscriber graph barrier (not estimator callback counters).
ready=false
for i in $(seq 1 60); do
  kill -0 "$lio" "$rec"
  if [[ -f "$out/recorder.ready" ]] && grep -Fq 'Map init success' "$out/localization.log"; then
    timeout 4s ros2 topic info /livox/imu --no-daemon > "$out/imu-discovery.txt" 2>&1 || true
    timeout 4s ros2 topic info /rtk/livox_lidar --no-daemon > "$out/lidar-discovery.txt" 2>&1 || true
    if grep -Eq 'Subscription count: [1-9][0-9]*' "$out/imu-discovery.txt" && grep -Eq 'Subscription count: [1-9][0-9]*' "$out/lidar-discovery.txt"; then ready=true; break; fi
  fi
  sleep 1
done
test "$ready" = true
timeout --kill-after=15s 180s ros2 bag play "$bag" --clock --rate 1.0 --delay 2 --playback-duration 90 --disable-keyboard-controls --topics /rtk/livox_lidar /livox/imu > "$out/play.log" 2>&1
sleep 5
kill -0 "$lio" "$rec"
kill -TERM "$lio"
for i in $(seq 1 30); do kill -0 "$lio" 2>/dev/null || break; sleep 1; done
if kill -0 "$lio" 2>/dev/null; then exit 1; fi
wait "$lio";lio=""
kill -TERM "$rec";wait "$rec" || true;rec=""
mv "$out/mapping_imu.tum" "$out/localization_imu.tum"
grep -F 'Global ICP Converged Succeed' "$out/localization.log"
trap - EXIT
