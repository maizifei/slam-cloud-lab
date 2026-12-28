#!/usr/bin/env bash
set -eo pipefail
p="$1"; ev="$RUNNER_TEMP/evidence"; w="$RUNNER_TEMP/work"; here="$GITHUB_WORKSPACE/v2/prior_map_benchmark"; build="$RUNNER_TEMP/build-artifact"
mkdir -p "$ev/native" "$w/build" "$w/reload"
/usr/bin/python3 "$here/e06_b2e3b_native.py" prepare "$RUNNER_TEMP/variants" "$p" "$w/input" "$ev" S5
rm -rf "$RUNNER_TEMP/variants"
echo "ac19153a395b822635b0626f8166e79eb5d8adace4c20ac9b936bbba381a1ab0  $build/S5-install.tgz" | sha256sum -c -
tar -xzf "$build/S5-install.tgz" -C "$w/build"
image=ghcr.io/atinfinity/glim_localization@sha256:4f5bebc2d0a7d763b5522956b701641fbdd8ead166456e3b33c1784c4dee4657
docker pull "$image"
test "$(docker image inspect -f '{{.Id}}' "$image")" = sha256:15d86b04c83d2adae6a1a3efe0de02d343d615887b17dc008001033dbc6079c7
docker image inspect "$image" > "$ev/image-inspect.json"
/usr/bin/time -v -o "$ev/compile-host-time.txt" docker run --rm --network none \
  -v "$w/build:/ws/build:ro" -v "$w/input:/input:ro" -v "$ev:/evidence" -v "$build/native-binaries.sha256:/locks.sha256:ro" \
  "$image" bash -ec 'source /ws/build/install/setup.bash; sha256sum -c /locks.sha256; /ws/build/install/glim_localization/lib/glim_localization/map_compiler /input/map.pcd /evidence/native --grid-size 100 --voxel-size 0 --k-neighbors 10 --num-threads 2' 2>&1 | tee "$ev/compile.log"
/usr/bin/python3 "$here/e06_b2e3b_native.py" snapshot "$ev/native" "$ev/before.json"
docker run --rm --network none \
  -v "$w/build:/ws/build:ro" -v "$ev/native:/native:ro" -v "$w/reload:/work" -v "$build/native-binaries.sha256:/locks.sha256:ro" \
  "$image" bash -ec 'source /ws/build/install/setup.bash; sha256sum -c /locks.sha256; /ws/build/install/glim_localization/lib/glim_localization/map_compiler /native /work/reloaded --export-pcd /work/roundtrip.pcd' 2>&1 | tee "$ev/reload.log"
/usr/bin/python3 "$here/e06_b2e3b_native.py" verify S5 "$w/input" "$ev" "$w/reload/roundtrip.pcd"
