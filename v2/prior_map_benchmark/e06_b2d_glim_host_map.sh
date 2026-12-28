#!/usr/bin/env bash
set -eo pipefail
ds="$1"
here="$GITHUB_WORKSPACE/v2/prior_map_benchmark"
ev="$RUNNER_TEMP/s5-$ds"
work="$RUNNER_TEMP/s5work-$ds"
mkdir -p "$ev" "$work/reload"
# Isolate the only admitted input; discard the consumer bundle before native runs.
/usr/bin/python3 "$here/e06_b2d_geometry.py" prepare "$ds" "$RUNNER_TEMP/$ds-consumer/map.pcd" "$work/input" "$ev/input.json"
rm -rf "$RUNNER_TEMP/$ds-consumer"
/usr/bin/time -v -o "$ev/compile-host-time.txt" docker run --rm --network none \
  -v "$RUNNER_TEMP/s5build:/ws/build:ro" \
  -v "$here:/benchmark:ro" \
  -v "$work/input:/input:ro" -v "$ev:/evidence" \
  prior-glim:cpu bash /benchmark/e06_b2d_glim_map.sh > "$ev/compile-host.log" 2>&1
/usr/bin/python3 "$here/e06_b2d_geometry.py" snapshot "$ev/native" "$ev/before.json"
test -f "$ev/native/map_index.json"
docker run --rm --network none \
  -v "$RUNNER_TEMP/s5build:/ws/build:ro" \
  -v "$ev/native:/native:ro" -v "$work/reload:/work" \
  prior-glim:cpu bash -ec 'source /ws/build/install/setup.bash; /ws/build/install/glim_localization/lib/glim_localization/map_compiler /native /work/reloaded --export-pcd /work/roundtrip.pcd' 2>&1 | tee "$ev/reload.log"
/usr/bin/python3 "$here/e06_b2d_geometry.py" verify "$ds" "$work/input/map.pcd" "$work/reload/roundtrip.pcd" "$ev/native" "$ev/before.json" "$ev/receipt.json"
