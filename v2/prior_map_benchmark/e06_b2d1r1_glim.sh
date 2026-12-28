#!/usr/bin/env bash
set -eo pipefail
ds="$1"
w="$RUNNER_TEMP/work"; ev="$RUNNER_TEMP/evidence"
here="$GITHUB_WORKSPACE/v2/prior_map_benchmark"
mkdir -p "$w/build" "$w/reload" "$ev"
build="$RUNNER_TEMP/build-artifact"
maps="$RUNNER_TEMP/native-artifact"
echo "ac19153a395b822635b0626f8166e79eb5d8adace4c20ac9b936bbba381a1ab0  $build/S5-install.tgz" | sha256sum -c -
tar -xzf "$build/S5-install.tgz" -C "$w/build"
docker pull ghcr.io/atinfinity/glim_localization@sha256:4f5bebc2d0a7d763b5522956b701641fbdd8ead166456e3b33c1784c4dee4657
image=ghcr.io/atinfinity/glim_localization@sha256:4f5bebc2d0a7d763b5522956b701641fbdd8ead166456e3b33c1784c4dee4657
docker image inspect "$image" > "$ev/image-inspect.json"
test "$(docker image inspect -f '{{.Id}}' "$image")" = sha256:15d86b04c83d2adae6a1a3efe0de02d343d615887b17dc008001033dbc6079c7
/usr/bin/python3 "$here/e06_b2d_geometry.py" prepare "$ds" "$RUNNER_TEMP/consumer/map.pcd" "$w/input" "$ev/input.json"
rm -rf "$RUNNER_TEMP/consumer"
# Retain exact maps from failed D1 jobs; no recompile or parameter change.
/usr/bin/python3 - "$maps" "$here" "$ds" <<'PY2'
import json,sys
from pathlib import Path
sys.path.insert(0,sys.argv[2])
from e06_b2d_geometry import snapshot
m=Path(sys.argv[1]); s=json.loads((Path(sys.argv[2])/'evidence/e06/B2-D1/summary.json').read_text())
assert snapshot(m/'native')==s['maps']['S5-'+sys.argv[3]]['native_files']
PY2
cp "$maps/before.json" "$ev/before.json"
docker run --rm --network none \
  -v "$w/build:/ws/build:ro" -v "$maps/native:/native:ro" -v "$w/reload:/work" \
  -v "$build/native-binaries.sha256:/locks.sha256:ro" \
  "$image" bash -ec 'source /ws/build/install/setup.bash; sha256sum -c /locks.sha256; /ws/build/install/glim_localization/lib/glim_localization/map_compiler /native /work/reloaded --export-pcd /work/roundtrip.pcd' 2>&1 | tee "$ev/reload.log"
/usr/bin/python3 "$here/e06_b2d1r1_geometry.py" "$ds" "$w/input/map.pcd" "$maps/native" "$w/reload/roundtrip.pcd" "$ev/before.json" "$ev/receipt.json"
