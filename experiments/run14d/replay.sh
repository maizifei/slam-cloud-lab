#!/usr/bin/env bash
set -euo pipefail
out="$(realpath evidence)/run14d"
mapdir=ws/src/super-lio/src/super_lio/run14c-map
mkdir -p "$mapdir"
cp prior_product/map.pcd "$mapdir/map.pcd"
echo "cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5  $mapdir/map.pcd" | sha256sum -c -
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/relocation_node"
test -x "$bin"
export ROS_DOMAIN_ID=67 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
lio="";rec="";hf=""
cleanup(){
  for pid in "$lio" "$rec" "$hf"; do
    if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  for pid in "$lio" "$rec" "$hf"; do
    if [[ -n "$pid" ]]; then
      for i in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
      kill -KILL "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
hfbin="$(ros2 pkg prefix rtk_hf_adapter)/lib/rtk_hf_adapter/rtk_hf_estimator"
test -x "$hfbin"
"$hfbin" --ros-args --params-file "$out/hf_core.yaml" --params-file "$out/adapter_params.yaml" -p use_sim_time:=true -r /imu_topic:=/livox/imu > "$out/hf.log" 2>&1 &
hf=$!
HF_GRAVITY_MODE=baseline HF_LIO_STATE_FILE="$out/lio_filter_state.csv" "$bin" --ros-args --params-file "$out/localization.yaml" -p use_sim_time:=true > "$out/localization.log" 2>&1 &
lio=$!
python3 experiments/run14b/record_pose.py "$out" > "$out/recorder.log" 2>&1 &
rec=$!
for i in $(seq 1 60); do
  kill -0 "$lio" "$rec" "$hf"
  if [[ -f "$out/recorder.ready" ]] && grep -Fq 'Map init success' "$out/localization.log"; then break; fi
  sleep 1
done
test -f "$out/recorder.ready"
# Wait for HF subscription as well as independent recorder before starting playback.
for i in $(seq 1 30); do
  kill -0 "$hf"
  timeout 5s ros2 topic info /lio/odom --no-daemon > "$out/topic_info.txt" 2>&1 || true
  if grep -Eq 'Subscription count: [2-9][0-9]*' "$out/topic_info.txt"; then break; fi
  sleep 1
done
grep -Eq 'Subscription count: [2-9][0-9]*' "$out/topic_info.txt"
grep -F 'Map init success' "$out/localization.log"
timeout --kill-after=15s 1000s ros2 bag play data/converted --clock --rate 1.0 --delay 2 --topics /rtk/livox_lidar /livox/imu > "$out/play.log" 2>&1
sleep 5
kill -0 "$lio" "$rec" "$hf"
kill -TERM "$lio"
for i in $(seq 1 30); do kill -0 "$lio" 2>/dev/null || break; sleep 1; done
if kill -0 "$lio" 2>/dev/null; then echo "::error::Localizer did not exit";exit 1;fi
wait "$lio";lio=""
kill -TERM "$rec";wait "$rec" || true;rec=""
kill -TERM "$hf"
for i in $(seq 1 40); do kill -0 "$hf" 2>/dev/null || break; sleep 1; done
if kill -0 "$hf" 2>/dev/null; then echo "::error::HF did not exit"; exit 1; fi
wait "$hf";hf=""
mv "$out/mapping_imu.tum" "$out/localization_imu.tum"
grep -F 'Global ICP Converged Succeed' "$out/localization.log"
echo "cdbc1b851cc36b2cf051e3cb6bcfe4f6f606a9b43731b68f61ce1ccfd4a187c5  $mapdir/map.pcd" | sha256sum -c -
trap - EXIT
