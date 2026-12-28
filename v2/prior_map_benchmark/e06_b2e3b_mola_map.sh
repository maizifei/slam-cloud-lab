#!/usr/bin/env bash
set -eo pipefail
p="$1"; ev="$RUNNER_TEMP/evidence"; w="$RUNNER_TEMP/work"; here="$GITHUB_WORKSPACE/v2/prior_map_benchmark"
mkdir -p "$ev/native" "$w"
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 "$here/e06_b2e3b_native.py" prepare "$RUNNER_TEMP/variants" "$p" "$w/input" "$ev" S4
rm -rf "$RUNNER_TEMP/variants"
exe() { local x; x="$(command -v "$1" || true)"; if [[ -z "$x" ]]; then x="$(find /opt/ros/jazzy -type f -name "$1" -executable -print -quit)"; fi; [[ -x "$x" ]]; printf '%s\n' "$x"; }
lo="$(exe mola-lidar-odometry-cli)"; txt2mm="$(exe txt2mm)"; mm2txt="$(exe mm2txt)"; mm_info="$(exe mm-info)"
for x in "$lo" "$txt2mm" "$mm2txt" "$mm_info"; do sha256sum "$x" >> "$ev/native-binaries.sha256"; "$x" --help > "$ev/$(basename "$x")-help.txt" 2>&1; ldd "$x" > "$ev/$(basename "$x")-ldd.txt"; ! grep -q 'not found' "$ev/$(basename "$x")-ldd.txt"; done
cd "$w"
/usr/bin/time -v -o "$ev/compile-time.txt" "$txt2mm" -i "$w/input/xyz.txt" -o "$ev/native/map.mm" -f xyz -l raw 2>&1 | tee "$ev/compile.log"
"$mm_info" "$ev/native/map.mm" 2>&1 | tee "$ev/mm-info.txt"
chmod a-w "$ev/native/map.mm"
/usr/bin/python3 "$here/e06_b2e3b_native.py" snapshot "$ev/native" "$ev/before.json"
flags=(); if grep -q -- '--no-header' "$ev/mm2txt-help.txt"; then flags+=(--no-header); fi
"$mm2txt" "$ev/native/map.mm" -l raw "${flags[@]}" 2>&1 | tee "$ev/reload.log"
/usr/bin/python3 "$here/e06_b2e3b_native.py" verify S4 "$w/input" "$ev" "$w/map_raw.txt"
