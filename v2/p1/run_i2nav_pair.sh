#!/usr/bin/env bash
set -eo pipefail
control="$(realpath benchmark-control/v2/p1)"
pair="$(realpath -m evidence/pair)"
mkdir -p "$pair"
cp "$control/request.json" "$pair/resolved-plan.json"
cp i2nav_ready/sha256.json "$pair/sha256.json"
python3 "$control/prepare.py" --i2nav
python3 i2nav/prepare_hf_quality_adapter.py
cp -r i2nav_hf_overlay v2_shared_overlay
python3 "$control/install_gate.py" --adapter i2nav --src v2_shared_overlay/src/rtk_hf_adapter/src --evidence "$pair"
for arm in legacy shared; do
  d=i2nav_hf_overlay
  if [[ "$arm" == shared ]]; then d=v2_shared_overlay; fi
  d="$(realpath "$d")"
  mkdir -p "$pair/$arm"
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    cd "$d"
    colcon build --base-paths src --packages-select rtk_hf_adapter --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    source install/local_setup.bash
    bin="$d/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator"
    sha256sum "$bin" > "$pair/$arm/binary-sha256.txt"
    "$bin" --self-test | tee "$pair/$arm/adapter-self-test.txt"
  )
done
mkdir -p evidence07e
python3 i2nav/gnss_audit.py evidence07e/preflight
for arm in legacy shared; do
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    d=i2nav_hf_overlay
    unset V2_GATE_PROFILE
    if [[ "$arm" == shared ]]; then d=v2_shared_overlay; export V2_GATE_PROFILE=i2nav_1hz_legacy; fi
    source "$d/install/local_setup.bash"
    export V2_HF_BINARY="$(realpath "$d/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator")"
    export I2NAV_FUSION_OUTPUT="$pair/$arm"
    export I2NAV_FUSION_VARIANT=recovery
    python3 i2nav/hf_short.py
  )
done
python3 - <<'PY'
import json,hashlib,pathlib
d=pathlib.Path('i2nav_ready')
for n,h in json.loads((d/'sha256.json').read_text()).items():
    with (d/n).open('rb') as f: assert hashlib.file_digest(f,'sha256').hexdigest()==h,n
PY
python3 "$control/compare.py" "$pair" i2nav-robot
