#!/usr/bin/env bash
set -eo pipefail
kind="$1"; bag="$2"; conversion="$3"; sequence="$4"
control="$(realpath benchmark-control/v2/p1)"
export PYTHONUNBUFFERED=1
mkdir -p evidence/pair
pair="$(realpath evidence/pair)"
case "$kind" in
  native) profile=native_10hz; dataset=rtk-slam;;
  run13) profile=msn_1hz_legacy; dataset=msn-de;;
  *) exit 2;;
esac
python3 "$control/prepare.py"
python3 experiments/run13rp1/receipts.py prepare "$bag" "$pair" "$conversion"
sha256sum "$bag"/* > "$pair/converted_hashes.txt"
cp "$control/request.json" "$pair/resolved-plan.json"
if [[ -f "$control/retry.json" ]]; then cp "$control/retry.json" "$pair/provenance.json"; fi
python3 - "$pair/resolved-plan.json" "$dataset" "$sequence" "$profile" <<'PY'
import json,sys
d=json.load(open(sys.argv[1]))
r=next(r for r in d['replays'] if r['dataset']==sys.argv[2])
assert (r['sequence'],r['profile'],r['variant'],r['rate'])==(sys.argv[3],sys.argv[4],'e2c_default',1)
PY
# The unchanged v1 cache is only the common HF/LIO underlay.
for arm in legacy shared; do
  mkdir -p "v2_${arm}_overlay/src"
  cp -r adapter/rtk_hf_adapter "v2_${arm}_overlay/src/rtk_hf_adapter"
done
python3 "$control/install_gate.py" --adapter "$kind" --stage replay --src v2_shared_overlay/src/rtk_hf_adapter/src --evidence "$pair"
for arm in legacy shared; do
  d="$(realpath "v2_${arm}_overlay")"
  mkdir -p "$pair/$arm"
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    cd "$d"
    colcon build --base-paths src --packages-select rtk_hf_adapter --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    source install/local_setup.bash
    bin="$d/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator"
    test "$(ros2 pkg prefix rtk_hf_adapter)" = "$d/install/rtk_hf_adapter"
    sha256sum "$bin" > "$pair/$arm/binary-sha256.txt"
    "$bin" --self-test | tee "$pair/$arm/adapter-self-test.txt"
  )
done
# Sequential arms reuse identical input, host and upstream cores rather than varying playback rate.
for arm in legacy shared; do
  (
    source /opt/ros/jazzy/setup.bash
    source ws/install/setup.bash
    source "v2_${arm}_overlay/install/local_setup.bash"
    test "$(ros2 pkg prefix rtk_hf_adapter)" = "$(realpath "v2_${arm}_overlay/install/rtk_hf_adapter")"
    unset V2_GATE_PROFILE RP1_TRANSPORT_FIXTURE_ONLY
    if [[ "$arm" == shared ]]; then export V2_GATE_PROFILE="$profile"; fi
    # Frozen R2R2 transport runner selects DDS domain by basename C00/C10/C01/C11.
    # Both arms use C00 and the same domain sequentially; preserve original runner.
    mkdir -p "$pair/$arm/C00"
    rc=0
    bash scripts/replay.sh "$bag" "$pair/$arm/C00" 1 e2c_default baseline || rc=$?
    find "$pair/$arm/C00" -maxdepth 1 -type f -exec mv -t "$pair/$arm" -- {} +
    rmdir "$pair/$arm/C00" || true
    exit "$rc"
  )
done
sha256sum -c "$pair/converted_hashes.txt"
# Exact callback and native factor association gate checks for both arms.
python3 - "$pair" <<'PY'
import json,sys
from pathlib import Path
sys.path.insert(0,'experiments/run13rp1')
import receipts
receipts.IDS=('legacy','shared')
receipts.verify(Path(sys.argv[1]))
PY
python3 "$control/compare.py" "$pair" "$dataset"
