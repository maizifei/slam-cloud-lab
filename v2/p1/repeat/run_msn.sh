#!/usr/bin/env bash
set -eo pipefail
bag="$1"; conversion="$2"; sequence="$3"
control="$(realpath benchmark-control/v2/p1)"
repeat="$control/repeat"
test "$sequence" = 07_1128_outdoor_campus
export PYTHONUNBUFFERED=1
unset V2_GATE_PROFILE RP1_TRANSPORT_FIXTURE_ONLY
mkdir -p evidence/repeat
root="$(realpath evidence/repeat)"
cp "$repeat/request.json" "$root/resolved-plan.json"
python3 "$repeat/validate.py"
python3 experiments/run13rp1/receipts.py prepare "$bag" "$root" "$conversion"
sha256sum "$bag"/* > "$root/converted_hashes.txt"
# Check actual post-patch source bytes without installing shared Gate.
PYTHONPATH="$control" python3 - <<'PY'
from pathlib import Path
from install_gate import EXPECTED,REPLAY_ESTIMATOR,digest
p=Path('adapter/rtk_hf_adapter/src')
assert digest((p/'gnss_quality.h').read_text())==EXPECTED['run13']
assert digest((p/'estimator.cpp').read_text())==REPLAY_ESTIMATOR['run13']
PY
mkdir -p v2_repeat_overlay/src
cp -r adapter/rtk_hf_adapter v2_repeat_overlay/src/rtk_hf_adapter
(
  source /opt/ros/jazzy/setup.bash
  source ws/install/setup.bash
  cd v2_repeat_overlay
  colcon build --base-paths src --packages-select rtk_hf_adapter --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
  source install/local_setup.bash
  install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator --self-test | tee "$root/adapter-self-test.txt"
)
for arm in r1 r2 r3; do
  mkdir -p "$root/$arm/C00"
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    source v2_repeat_overlay/install/local_setup.bash
    test "$(ros2 pkg prefix rtk_hf_adapter)" = "$(realpath v2_repeat_overlay/install/rtk_hf_adapter)"
    sha256sum "$(ros2 pkg prefix rtk_hf_adapter)/lib/rtk_hf_adapter/rtk_hf_estimator" "$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node" > "$root/$arm/binary-sha256.txt"
    rc=0
    bash scripts/replay.sh "$bag" "$root/$arm/C00" 1 e2c_default baseline || rc=$?
    find "$root/$arm/C00" -maxdepth 1 -type f -exec mv -t "$root/$arm" -- {} +
    rmdir "$root/$arm/C00" || true
    exit "$rc"
  )
done
sha256sum -c "$root/converted_hashes.txt"
python3 - "$root" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0,'experiments/run13rp1')
import receipts
receipts.IDS=('r1','r2','r3')
receipts.verify(Path(sys.argv[1]))
PY
# Same frozen RTK-only reference calibration; all three arms scored at identical reference epochs.
test ! -e evidence/run13b/R0
ln -s "$root/r1" evidence/run13b/R0
trap 'rm -f evidence/run13b/R0' EXIT
.msn-venv/bin/python experiments/run13c/evaluate.py
rm -f evidence/run13b/R0
trap - EXIT
.msn-venv/bin/python "$repeat/msn_reference.py" "$root"
python3 "$repeat/report.py" "$root" msn-de
