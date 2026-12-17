#!/usr/bin/env bash
set -euo pipefail
out="$(realpath evidence)/run14b"
mkdir -p "$out" map_product
mapdir=ws/src/super-lio/src/super_lio/run14b-map
test ! -e "$mapdir"
mkdir -p "$mapdir"
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node"
reloc="$(ros2 pkg prefix super_lio)/lib/super_lio/relocation_node"
test -x "$bin"; test -x "$reloc"
python3 - "$out" <<'PY'
import pathlib,yaml,sys
out=pathlib.Path(sys.argv[1]); d=yaml.safe_load(open("config/rtk_slam/super_lio.yaml"))
p=d["/**"]["ros__parameters"]
p.update(yaml.safe_load(open("experiments/run14b/mapping_overlay.yaml")))
(out/"mapping.yaml").write_text(yaml.safe_dump(d))
p.update({"lio.map.save_map":False,"lio.relocation.update_map":False,"lio.relocation.init_pose":[0.,0.,0.,0.,0.,0.]})
(out/"load_only.yaml").write_text(yaml.safe_dump(d))
PY
export ROS_DOMAIN_ID=65 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
lio=""; rec=""; reader=""
cleanup(){
  for pid in "$lio" "$rec" "$reader"; do
    if [[ -n "$pid" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  for pid in "$lio" "$rec" "$reader"; do
    if [[ -n "$pid" ]]; then
      for i in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
      kill -KILL "$pid" 2>/dev/null || true
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
HF_GRAVITY_MODE=baseline HF_LIO_STATE_FILE="$out/lio_filter_state.csv" "$bin" --ros-args --params-file "$out/mapping.yaml" -p use_sim_time:=true > "$out/lio.log" 2>&1 &
lio=$!
python3 experiments/run14b/record_pose.py "$out" > "$out/recorder.log" 2>&1 &
rec=$!
for i in $(seq 1 45); do
  kill -0 "$lio" "$rec"
  test ! -f "$out/recorder.ready" || break
  sleep 1
done
test -f "$out/recorder.ready"
timeout --kill-after=15s 1200s ros2 bag play data/converted --clock --rate 1.0 --delay 2 --topics /rtk/livox_lidar /livox/imu > "$out/play.log" 2>&1
sleep 5
kill -0 "$lio" "$rec"
kill -TERM "$lio"
for i in $(seq 1 180); do
  kill -0 "$lio" 2>/dev/null || break
  sleep 1
done
if kill -0 "$lio" 2>/dev/null; then echo "::error::Map writer did not exit"; exit 1; fi
wait "$lio"; lio=""
kill -TERM "$rec"; wait "$rec" || true; rec=""
test -s "$mapdir/map.pcd"
grep -F 'Saved map' "$out/lio.log"
python3 experiments/run14b/validate_map.py "$mapdir/map.pcd" "$out" map_product
# Load the actual produced map, without running a localization replay.
"$reloc" --ros-args --params-file "$out/load_only.yaml" > "$out/real-map-load.log" 2>&1 &
reader=$!
for i in $(seq 1 120); do
  kill -0 "$reader"
  if grep -Fq 'Map init success' "$out/real-map-load.log"; then break; fi
  sleep 1
done
grep -F 'Map init success' "$out/real-map-load.log"
kill -TERM "$reader"
for i in $(seq 1 30); do kill -0 "$reader" 2>/dev/null || break; sleep 1; done
if kill -0 "$reader" 2>/dev/null; then echo "::error::Map loader did not exit"; exit 1; fi
wait "$reader"; reader=""
cp "$out/real-map-load.log" map_product/
python3 - <<'PY'
import json,pathlib
p=pathlib.Path("map_product/map_manifest.json"); d=json.loads(p.read_text());d["native_relocation_load_pass"]=True;p.write_text(json.dumps(d,indent=2)+"\n")
PY
trap - EXIT
