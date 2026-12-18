#!/usr/bin/env bash
set -eo pipefail
root="$(pwd)"
source /opt/ros/jazzy/setup.bash
source ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1
export ROS_LOG_DIR="$root/evidence/ros-logs"
mkdir -p evidence/ros-logs
lio_bin="$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node"
test -x "$lio_bin"
run_case() (
  set -eo pipefail
  case_name="$1"; domain="$2"; dir="$root/evidence/$case_name"
  mkdir -p "$dir"
  export ROS_DOMAIN_ID="$domain"
  lio_pid=; cap_pid=; player_pid=
  cleanup(){
    for pid in "$player_pid" "$lio_pid" "$cap_pid"; do if [[ -n "$pid" ]]; then kill -INT "$pid" 2>/dev/null || true; fi; done
    for i in {1..10}; do
      alive=0
      for pid in "$player_pid" "$lio_pid" "$cap_pid"; do if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then alive=1; fi; done
      [[ $alive == 0 ]] && break
      sleep 1
    done
    for pid in "$player_pid" "$lio_pid" "$cap_pid"; do if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; fi; done
  }
  trap cleanup EXIT
  python3 "$root/experiments/run13e3ddbr/capture.py" "$dir/lio-odom.csv" "$dir/capture-ready" >"$dir/capture.log" 2>&1 &
  cap_pid=$!
  HF_E2CR2R2_TRACE_DIR="$dir" HF_GRAVITY_MODE=baseline HF_LIO_STATE_FILE="$dir/lio-filter-state.csv" "$lio_bin" --ros-args --params-file "$root/evidence/$case_name.yaml" -p use_sim_time:=true >"$dir/lio.log" 2>&1 &
  lio_pid=$!
  for i in {1..20}; do [[ -f "$dir/capture-ready" ]] && break; sleep 1; done
  test -f "$dir/capture-ready" || exit 2
  sleep 4
  kill -0 "$lio_pid" || exit 2; kill -0 "$cap_pid" || exit 2
  timeout --signal=TERM --kill-after=15s 300s ros2 bag play "$root/evidence/prepared" --clock --rate 0.5 --start-paused --disable-keyboard-controls --wait-for-all-acked 5000 --qos-profile-overrides-path "$root/evidence/qos.yaml" >"$dir/play.log" 2>&1 &
  player_pid=$!
  timeout --kill-after=5s 110s python3 "$root/experiments/run13e3ddbr/start_gate.py" "$dir/startup-gate.json" >"$dir/startup-gate.log" 2>&1 || exit 2
  kill -0 "$lio_pid" || exit 2; kill -0 "$cap_pid" || exit 2; kill -0 "$player_pid" || exit 2
  set +e
  wait "$player_pid"
  rc=$?
  player_pid=
  sleep 8
  kill -0 "$lio_pid"; live=$?
  kill -0 "$cap_pid"; capture_live=$?
  printf 'player_exit=%s\nlio_alive_after_play=%s\ncapture_alive_after_play=%s\n' "$rc" "$((live==0))" "$((capture_live==0))" >"$dir/status.txt"
  set -e
  if [[ $rc != 0 || $live != 0 || $capture_live != 0 ]]; then exit 2; fi
)
for spec in 'urdf_identity 83' 'raw_axes_rz90 84'; do
  read -r name domain <<<"$spec"
  rc=0; run_case "$name" "$domain" || rc=$?
  printf '%s,%s\n' "$name" "$rc" >> evidence/replay-exit.csv
done
