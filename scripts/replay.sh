#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
bag="$1"; out="$2"; rate="${3:-1}"; variant="${4:-baseline}"; gravity="${5:-baseline}"
mkdir -p "$out"; out="$(realpath "$out")"
python3 "$root/scripts/render_params.py" "$root/config/rtk_slam/experiment.yaml" "$out/adapter_params.yaml" "$out" "$variant"
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
# Launch binaries directly so shutdown signals reach the actual ROS nodes.
lio_bin="$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node"
hf_bin="$(ros2 pkg prefix rtk_hf_adapter)/lib/rtk_hf_adapter/rtk_hf_estimator"
test -x "$lio_bin"; test -x "$hf_bin"
echo "[$(date -Is)] Starting LIO and HF nodes"
HF_GRAVITY_MODE="$gravity" HF_LIO_STATE_FILE="$out/lio_filter_state.csv" "$lio_bin" --ros-args --params-file "$root/config/rtk_slam/super_lio.yaml" -p use_sim_time:=true > "$out/lio.log" 2>&1 &
lio=$!
"$hf_bin" --ros-args --params-file "$root/config/rtk_slam/hf_core.yaml" --params-file "$out/adapter_params.yaml" -p use_sim_time:=true -r /imu_topic:=/livox/imu > "$out/hf.log" 2>&1 &
hf=$!
cleanup(){
    local p i failed=0
    echo "[$(date -Is)] Stopping LIO and HF"
    kill -TERM "$lio" "$hf" 2>/dev/null || true
    for ((i=0;i<30;i++)); do
        if ! kill -0 "$lio" 2>/dev/null && ! kill -0 "$hf" 2>/dev/null; then break; fi
        sleep 1
    done
    for p in "$lio" "$hf"; do
        if kill -0 "$p" 2>/dev/null; then
            echo "::error::Node $p failed graceful shutdown within 30 seconds"
            kill -KILL "$p" 2>/dev/null || true
            failed=1
        fi
        wait "$p" 2>/dev/null || failed=1
    done
    return "$failed"
}
show_logs(){
    for f in lio hf play; do
        echo "=== ${f}.log (last 60 lines) ==="
        if [[ -f "$out/$f.log" ]]; then tail -n 60 "$out/$f.log" | cut -c1-1000; fi
    done
}
on_exit(){ local rc=$?; trap - EXIT; cleanup || true; show_logs; exit "$rc"; }
trap on_exit EXIT
sleep 5
kill -0 "$lio" "$hf"
echo "[$(date -Is)] Checking ROS topics"
timeout --kill-after=5s 25s ros2 topic list --no-daemon > "$out/topics.txt"
cat "$out/topics.txt"
# Bound bag playback using actual metadata duration, requested rate and generous startup margin.
limit="$(python3 - "$bag/metadata.yaml" "$rate" <<'META'
import math,sys,yaml
d=yaml.safe_load(open(sys.argv[1]))['rosbag2_bagfile_information']['duration']['nanoseconds']/1e9
print(math.ceil(2*d/float(sys.argv[2])+180))
META
)"
echo "[$(date -Is)] Starting bag playback at rate=$rate, timeout=${limit}s"
timeout --signal=TERM --kill-after=15s "${limit}s" ros2 bag play "$bag" --clock --rate "$rate" --delay 2 > "$out/play.log" 2>&1
echo "[$(date -Is)] Bag playback finished"
sleep 3
kill -0 "$lio" "$hf"
rc=0; cleanup || rc=$?
trap - EXIT
show_logs
if ((rc!=0)); then exit "$rc"; fi
echo "[$(date -Is)] Validating fusion outputs"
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
