#!/usr/bin/env bash
set -eo pipefail
ds="$1"; ev="$RUNNER_TEMP/evidence"; work="$RUNNER_TEMP/work"; build="$RUNNER_TEMP/build-artifact"
mkdir -p "$ev" "$work/build" "$work/native-work"
echo "ac19153a395b822635b0626f8166e79eb5d8adace4c20ac9b936bbba381a1ab0  $build/S5-install.tgz" | sha256sum -c -
tar -xzf "$build/S5-install.tgz" -C "$work/build"
image=ghcr.io/atinfinity/glim_localization@sha256:4f5bebc2d0a7d763b5522956b701641fbdd8ead166456e3b33c1784c4dee4657
docker pull "$image"
test "$(docker image inspect -f '{{.Id}}' "$image")" = sha256:15d86b04c83d2adae6a1a3efe0de02d343d615887b17dc008001033dbc6079c7
docker image inspect "$image" > "$ev/image-inspect.json"
test "$(git -C "$GITHUB_WORKSPACE/glim-src" rev-parse HEAD)" = df7c548796f749e069fc9ece57271f9ab733b4ad
docker run --rm --network none \
   -e E06_LONG_PROFILE="${E06_LONG_PROFILE:-}" -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=2 -e E06_SEED_PROFILE="${E06_SEED_PROFILE:-}" -e E06_SCAN_GAP_PROFILE="${E06_SCAN_GAP_PROFILE:-}" -e E06_SCAN_GAP_STAGE="${E06_SCAN_GAP_STAGE:-E06-B2-E2-B}" -e E06_SCAN_MASK_PROFILE="${E06_SCAN_MASK_PROFILE:-}" -e E06_MAP_PROFILE="${E06_MAP_PROFILE:-}" \
   -v "$work/build:/ws/build:ro" -v "$GITHUB_WORKSPACE/glim-src:/ws/src/glim_localization:ro" \
   -v "$RUNNER_TEMP/runtime:/runtime:ro" -v "$RUNNER_TEMP/native-map/native:/native:ro" \
   -v "$GITHUB_WORKSPACE/v2/prior_map_benchmark:/benchmark:ro" \
   -v "$work/native-work:/work" -v "$ev:/evidence" -v "$build/native-binaries.sha256:/locks.sha256:ro" \
   "$image" bash -ec 'source /ws/build/install/setup.bash; sha256sum -c /locks.sha256; ldd /ws/build/install/glim_localization/lib/glim_localization/glim_localization_replay | tee /evidence/replay-ldd.txt; ! grep -q "not found" /evidence/replay-ldd.txt; env -u PYTHONPATH "$GLIM_LOC_PYTHON" -u /benchmark/e06_b2d2b_glim.py "$1"' bash "$ds" 2>&1 | tee "$ev/driver.log"

