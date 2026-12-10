#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; out="$2"; rate="${3:-1}"
mkdir -p "$out"; out="$(realpath "$out")"
python3 "$root/scripts/render_params.py" "$root/config/rtk_slam/experiment.yaml" "$out/adapter_params.yaml" "$out"
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
ros2 run super_lio super_lio_node --ros-args --params-file "$root/config/rtk_slam/super_lio.yaml" -p use_sim_time:=true > "$out/lio.log" 2>&1 &
lio=$!
ros2 run rtk_hf_adapter rtk_hf_estimator --ros-args --params-file "$root/config/rtk_slam/hf_core.yaml" --params-file "$out/adapter_params.yaml" -p use_sim_time:=true -r /imu_topic:=/livox/imu > "$out/hf.log" 2>&1 &
hf=$!
cleanup(){ kill -INT "$lio" "$hf" 2>/dev/null || true; wait "$lio" 2>/dev/null || true; wait "$hf" 2>/dev/null || true; }
trap cleanup EXIT
sleep 5
kill -0 "$lio" "$hf"
ros2 topic list > "$out/topics.txt"
ros2 bag play "$bag" --clock --rate "$rate" --delay 2 > "$out/play.log" 2>&1
sleep 3
kill -0 "$lio" "$hf"
cleanup; trap - EXIT
python3 - "$out" <<'PY'
import json,sys,pathlib
p=pathlib.Path(sys.argv[1]); s=json.loads((p/'adapter_summary.json').read_text()); print(s)
assert s['lio_received']>10 and s['lio_submitted']>10, 'LIO not fused'
assert s['heading_locked'] and s['gnss_submitted']>0 and s['global_samples']>10, 'no global fusion'
for name in ['lio_local.tum','hf_local.tum','traj_online.txt']:
    rows=[list(map(float,l.split())) for l in (p/name).read_text().splitlines()]
    assert rows and all(len(r)==8 for r in rows),name
    import math
    assert all(math.isfinite(x) for r in rows for x in r),name
    assert all(a[0]<b[0] for a,b in zip(rows,rows[1:])),name
PY
