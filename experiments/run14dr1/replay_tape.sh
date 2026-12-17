#!/usr/bin/env bash
set -euo pipefail
out="$(realpath evidence)/run14dr1/tape"
export ROS_DOMAIN_ID=68 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
hfbin="$(ros2 pkg prefix rtk_hf_adapter)/lib/rtk_hf_adapter/rtk_hf_estimator"
"$hfbin" --ros-args --params-file "$out/hf_core.yaml" --params-file "$out/adapter_params.yaml" -p use_sim_time:=true -r /imu_topic:=/livox/imu > "$out/hf.log" 2>&1 &
hf=$!
trap 'kill -TERM "$hf" 2>/dev/null || true; wait "$hf" || true' EXIT
for i in $(seq 1 30); do
  kill -0 "$hf"
  timeout 5s ros2 topic info /lio/odom --no-daemon > "$out/topic_info.txt" 2>&1 || true
  if grep -Eq 'Subscription count: [1-9][0-9]*' "$out/topic_info.txt"; then break; fi
  sleep 1
done
grep -Eq 'Subscription count: [1-9][0-9]*' "$out/topic_info.txt"
timeout --kill-after=15s 1000s ros2 bag play data/run14dr1_tape --clock --rate 1.0 --delay 2 > "$out/play.log" 2>&1
sleep 5
kill -0 "$hf";kill -TERM "$hf"
for i in $(seq 1 40); do kill -0 "$hf" 2>/dev/null || break; sleep 1; done
if kill -0 "$hf" 2>/dev/null; then kill -KILL "$hf"; exit 1;fi
wait "$hf";trap - EXIT
cp "$out/hf/lio_local.tum" "$out/localization_imu.tum"
