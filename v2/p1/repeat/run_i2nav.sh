#!/usr/bin/env bash
set -eo pipefail
control="$(realpath benchmark-control/v2/p1)"
repeat="$control/repeat"
root="$(realpath -m evidence/repeat)"
mkdir -p "$root"
cp "$repeat/request.json" "$root/resolved-plan.json"
cp i2nav_ready/sha256.json "$root/sha256.json"
python3 "$repeat/validate.py"
export I2NAV_FUSION_MODE=full I2NAV_FUSION_RATE=1 I2NAV_FUSION_VARIANT=recovery
unset V2_GATE_PROFILE V2_HF_BINARY
python3 i2nav/prepare_hf_quality_adapter.py
PYTHONPATH="$control" python3 - <<'PY'
from pathlib import Path
from install_gate import EXPECTED,ESTIMATOR,digest
p=Path('i2nav_hf_overlay/src/rtk_hf_adapter/src')
assert digest((p/'gnss_quality.h').read_text())==EXPECTED['i2nav']
assert digest((p/'estimator.cpp').read_text())==ESTIMATOR['i2nav']
PY
# Preserve source-only shared overlay before the legacy build.
cp -r i2nav_hf_overlay v2_shared_overlay
build_overlay(){
  local d="$1"
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    cd "$d"
    colcon build --base-paths src --packages-select rtk_hf_adapter --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    source install/local_setup.bash
    install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator --self-test
  )
}
check_input(){
  cmp -s "$root/sha256.json" i2nav_ready/sha256.json
  python3 - <<'PY'
import json,hashlib,pathlib
d=pathlib.Path('i2nav_ready')
for n,h in json.loads((d/'sha256.json').read_text()).items():
    with (d/n).open('rb') as f: assert hashlib.file_digest(f,'sha256').hexdigest()==h,n
PY
}
build_overlay i2nav_hf_overlay | tee "$root/adapter-self-test.txt"
mkdir -p evidence07e
python3 i2nav/gnss_audit.py evidence07e/preflight
run_arm(){
  local arm="$1" d="$2"
  mkdir -p "$root/$arm"
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    source "$d/install/local_setup.bash"
    local bin
    bin="$(realpath "$d/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator")"
    test "$(ros2 pkg prefix rtk_hf_adapter)" = "$(realpath "$d/install/rtk_hf_adapter")"
    sha256sum "$bin" "$(ros2 pkg prefix super_lio)/lib/super_lio/super_lio_node" > "$root/$arm/binary-sha256.txt"
    export I2NAV_FUSION_OUTPUT="$root/$arm"
    if [[ "$arm" == candidate ]]; then
      export V2_GATE_PROFILE=i2nav_1hz_legacy V2_HF_BINARY="$bin"
    else
      unset V2_GATE_PROFILE V2_HF_BINARY
    fi
    python3 i2nav/hf_short.py
  )
}
for arm in r1 r2; do run_arm "$arm" i2nav_hf_overlay; done
check_input
python3 "$repeat/report.py" "$root" i2nav-robot
# Preserve repeatability verdict regardless of optional migration outcome.
mkdir -p "$root/baseline"
cp "$root/repeatability.json" "$root/baseline/comparison.json"
if python3 - "$root/repeatability.json" <<'PY'
import json,sys
sys.exit(0 if json.load(open(sys.argv[1]))['repeatability_pass'] else 1)
PY
then
  python3 "$control/install_gate.py" --adapter i2nav --src v2_shared_overlay/src/rtk_hf_adapter/src --evidence "$root"
  python3 "$control/prepare.py" --i2nav
  build_overlay v2_shared_overlay | tee "$root/candidate-adapter-self-test.txt"
  run_arm candidate v2_shared_overlay
  check_input
  python3 "$repeat/report.py" "$root" i2nav-robot --phase candidate
else
  printf '%s\n' '{"candidate":"skipped","reason":"same-binary 1x repeatability failed existing thresholds","promotion":false}' > "$root/qualification.json"
fi
