#!/usr/bin/env python3
"""RP1-R runner script patch; no changes to core algorithms or cache fingerprints.

The R2R2 paused-player gate is authoritative. A one-shot pre-player CLI probe
can see only /parameter_events and /rosout during DDS discovery, and is not a
valid readiness gate. Remove it rather than weaken the actual endpoint gate.
"""
from pathlib import Path
import sys
p=Path(sys.argv[1])
s=p.read_text()
old='''echo "[$(date -Is)] Checking ROS topics"
timeout --kill-after=5s 25s ros2 topic list --no-daemon > "$out/topics.txt"
cat "$out/topics.txt"
timeout --kill-after=5s 25s ros2 topic info /livox/imu --verbose --no-daemon > "$out/imu_topic_info.txt"
'''
assert s.count(old)==1,"unexpected pre-player probe contract"
s=s.replace(old,'''echo "[$(date -Is)] Starting paused player before authoritative DDS readiness check"
''',1)
for item in ('--start-paused','--wait-for-all-acked 5000','sensor_qos.yaml',
             'timeout --kill-after=5s 110s python3 "$root/experiments/run13e2cr2r2/start_gate.py" "$out/startup_gate.json"',
             'HF_E2CR2R2_TRACE_DIR="$out"','HF_E2CR2_IMU_TRACE="$out/imu_received_ns.txt"'):
    assert s.count(item)==1,item
anchor='mkdir -p "$out"; out="$(realpath "$out")"'
assert s.count(anchor)==1
s=s.replace(anchor,anchor+'''
if [[ "${RP1_TRANSPORT_FIXTURE_ONLY:-0}" == 1 ]]; then
    test -f "$bag/TRANSPORT_FIXTURE_ONLY" || { echo "::error::Transport-only mode forbidden on real datasets"; exit 2; }
fi''',1)
anchor='echo "[$(date -Is)] Validating fusion outputs"'
assert s.count(anchor)==1
s=s.replace(anchor,'''if [[ "${RP1_TRANSPORT_FIXTURE_ONLY:-0}" == 1 ]]; then
    echo "Transport fixture completed; no fusion metric or quality claim."
    exit 0
fi
'''+anchor,1)
assert s.index('--start-paused')<s.index('start_gate.py')<s.index('wait "$player"\nplayer=""')
p.write_text(s)
print("RP1-R replay script contract patched: paused reliable player then stable graph gate")
