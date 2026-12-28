#!/usr/bin/env bash
set -eo pipefail
ds="$1"; consumer="$2"; evidence="$3"; work="$4"
here="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$evidence/native" "$work"
apt-get -qq -o Acquire::Retries=2 update
apt-cache policy ros-jazzy-mola-lidar-odometry ros-jazzy-mp2p-icp > "$evidence/apt-policy.txt"
apt-get -y -qq --no-install-recommends -o Acquire::Retries=2 install ros-jazzy-mola-lidar-odometry ros-jazzy-mp2p-icp python3-numpy time
dpkg-query -W -f='${Package}\t${Version}\n' > "$evidence/packages.tsv"
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix mola_lidar_odometry | tee "$evidence/ros-package.txt"
exe() {
  local path
  path="$(command -v "$1" || true)"
  if [[ -z "$path" ]]; then
    path="$(find /opt/ros/jazzy -type f -name "$1" -executable -print -quit)"
  fi
  [[ -x "$path" ]] || { echo "cannot find native $1" >&2; return 1; }
  printf '%s\n' "$path"
}
lo="$(exe mola-lidar-odometry-cli)"
txt2mm="$(exe txt2mm)"
mm2txt="$(exe mm2txt)"
mm_info="$(exe mm-info)"
for native in "$lo" "$txt2mm" "$mm2txt" "$mm_info"; do
  sha256sum "$native" >> "$evidence/native-binaries.sha256"
  "$native" --help > "$evidence/$(basename "$native")-help.txt" 2>&1
  ldd "$native" > "$evidence/$(basename "$native")-ldd.txt"
  ! grep -q 'not found' "$evidence/$(basename "$native")-ldd.txt"
done
/usr/bin/python3 "$here/e06_b2d_geometry.py" prepare "$ds" "$consumer/map.pcd" "$work/input" "$evidence/input.json" --txt "$work/xyz.txt"
rm -rf "$consumer"
cd "$work"
/usr/bin/time -v -o "$evidence/compile-time.txt" "$txt2mm" -i "$work/xyz.txt" -o "$evidence/native/map.mm" -f xyz -l raw 2>&1 | tee "$evidence/compile.log"
"$mm_info" "$evidence/native/map.mm" 2>&1 | tee "$evidence/mm-info.txt"
/usr/bin/python3 "$here/e06_b2d_geometry.py" snapshot "$evidence/native" "$evidence/before.json"
chmod a-w "$evidence/native/map.mm"
flags=()
if grep -q -- '--no-header' "$evidence/mm2txt-help.txt"; then flags+=(--no-header); fi
"$mm2txt" "$evidence/native/map.mm" -l raw "${flags[@]}" 2>&1 | tee "$evidence/reload.log"
/usr/bin/python3 "$here/e06_b2d_geometry.py" verify "$ds" "$work/input/map.pcd" "$work/map_raw.txt" "$evidence/native" "$evidence/before.json" "$evidence/receipt.json" --txt
