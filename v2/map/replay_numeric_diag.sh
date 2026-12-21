#!/usr/bin/env bash
# No GNSS, HF, historical reference, or map mutation.
set -euo pipefail
out="$(realpath "$1")"; arm="$2"; bag="$(realpath runner-input/sensors)"
cfg="$(realpath map-input/localization.yaml)"
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/relocation_node"
[[ "$bin" == */map-diag-install/*/lib/super_lio/relocation_node ]]
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
export MAP_DIAG_RELIABLE=1 MAP_DIAG_SERIAL=0 MAP_DIAG_INIT_X=0
case "$arm" in
  baseline1) export ROS_DOMAIN_ID=76;;
  baseline2) export ROS_DOMAIN_ID=77;;
  plus_x) export ROS_DOMAIN_ID=78 MAP_DIAG_INIT_X=0.00002;;
  minus_x) export ROS_DOMAIN_ID=79 MAP_DIAG_INIT_X=-0.00002;;
  serial) export ROS_DOMAIN_ID=80 MAP_DIAG_SERIAL=1;;
  *) exit 2;;
esac
export MAP_DIAG_RECEIPT_DIR="$out"
lio="";rec=""
cleanup() {
  for pid in "$lio" "$rec"; do [[ -z "$pid" ]] || kill -TERM "$pid" 2>/dev/null || true; done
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
for i in $(seq 1 30); do kill -0 "$lio" "$rec"; grep -Fq 'Map init success' "$out/localization.log" && break; sleep 1; done
grep -Fq 'Map init success' "$out/localization.log"
python3 benchmark-control/v2/runner/graph_barrier.py --kind livox --imu /livox/imu --lidar /rtk/livox_lidar --out "$out/qualification.json" > "$out/graph.log" 2>&1
for i in $(seq 1 20); do test ! -f "$out/recorder.ready" || break; sleep 0.25; done
test -f "$out/recorder.ready"
# Same reliable publisher for all three; only subscriber policy differs.
timeout --kill-after=15s 180s ros2 bag play "$bag" --clock --rate 1.0 --delay 3 --playback-duration 60 --disable-keyboard-controls --qos-profile-overrides-path "$PWD/evidence/v2-map-numeric-d2/sensor_qos.yaml" --topics /rtk/livox_lidar /livox/imu > "$out/play.log" 2>&1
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
