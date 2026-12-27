#!/usr/bin/env bash
set -Eeuo pipefail
METHOD="$1"
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$(realpath -m "$2")"
WORK="$(mktemp -d)"
mkdir -p "$OUT"
exec > >(tee "$OUT/build-run.log") 2>&1
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2 CMAKE_BUILD_PARALLEL_LEVEL=2
export PIP_DISABLE_PIP_VERSION_CHECK=1
stage=setup
finish() {
    status=$?
    printf '{"stage":"%s","exit_code":%s}\n' "$stage" "$status" > "$OUT/exit.json"
    python -m pip freeze > "$OUT/pip-freeze.txt" || true
    dpkg-query -W > "$OUT/dpkg.txt" || true
    rm -rf "$WORK"
}
trap finish EXIT
clone() {
  local id="$1"
  read -r repo sha < <(python - "$HERE/upstream-lock.json" "$id" <<'PY'
import json,sys
x=json.load(open(sys.argv[1]))[sys.argv[2]]
print(x['repo'],x['sha'])
PY
)
  git init -q "$WORK/$id"
  git -C "$WORK/$id" remote add origin "https://github.com/$repo.git"
  git -C "$WORK/$id" fetch --depth=1 origin "$sha"
  git -C "$WORK/$id" checkout --detach FETCH_HEAD
  test "$(git -C "$WORK/$id" rev-parse HEAD)" = "$sha"
  git -C "$WORK/$id" submodule update --init --recursive --depth=1
  printf '%s %s %s\n' "$id" "$repo" "$sha" >> "$OUT/source-revisions.txt"
  git -C "$WORK/$id" submodule status --recursive >> "$OUT/source-revisions.txt"
}
apt() { sudo apt-get -qq update && sudo apt-get -qq install -y --no-install-recommends "$@"; }
stage=source
case "$METHOD" in
bbs)
  clone bbs
  stage=dependencies
  apt libeigen3-dev libboost-dev libboost-filesystem-dev libboost-system-dev
  stage=build
  cmake -S "$WORK/bbs" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_CUDA=OFF
  cmake --build "$WORK/build" -j2
  g++ -std=c++17 -O2 -fopenmp -I"$WORK/bbs/thirdparty/Eigen" -I/usr/include/eigen3 -I"$WORK/bbs/bbs3d/include" "$HERE/bbs_smoke.cpp" -L"$WORK/build" -lcpu_bbs3d -lboost_filesystem -lboost_system -Wl,-rpath,"$WORK/build" -o "$WORK/bbs-smoke"
  stage=synthetic
  set +e
  /usr/bin/time -v -o "$OUT/time.txt" timeout 90 "$WORK/bbs-smoke" | tee "$OUT/native-result.txt"
  rc=${PIPESTATUS[0]}
  set -e
  python - "$OUT" <<'PY'
import pathlib,json,sys
p=pathlib.Path(sys.argv[1]); lines=[x for x in (p/'native-result.txt').read_text().splitlines() if x.startswith('GLOC_JSON ')]
assert len(lines)==1
d=json.loads(lines[0][10:]);d.update(method='bbs',scope='synthetic_native_cpu_gravity_known')
(p/'smoke.json').write_text(json.dumps(d,indent=2,allow_nan=False))
PY
  exit "$rc"
  ;;
inlier)
  clone inlier
  stage=dependencies
  apt libeigen3-dev
  python -m pip install 'numpy==1.26.4' 'cmake<4' ninja pybind11 scikit-build-core
  stage=build
  python -m pip install "$WORK/inlier"
  inlier doctor | tee "$OUT/inlier-doctor.txt"
  stage=synthetic
  /usr/bin/time -v -o "$OUT/time.txt" timeout 180 python "$HERE/smoke.py" inlier "$OUT" "$WORK/inlier"
  ;;
sc-kiss)
  clone sc; clone kiss
  stage=dependencies
  apt libpcl-dev libeigen3-dev libtbb-dev libflann-dev liblz4-dev libboost-all-dev
  python -m pip install 'numpy==1.26.4' 'cmake<4' ninja pybind11 scikit-build-core
  stage=build
  SC="$WORK/sc/cpp/module/Scancontext"
  # The upstream descriptor implementation does not use ROS or OpenCV symbols.
  sed -i '/^#include <opencv2\//d; /^#include <cv_bridge\//d; /^#include <pcl_conversions\//d' "$SC/Scancontext.h"
  git -C "$WORK/sc" diff > "$OUT/sc-compat.patch"
  g++ -std=c++17 -O2 -I"$SC" $(pkg-config --cflags pcl_common pcl_filters) "$HERE/sc_rank.cpp" "$SC/Scancontext.cpp" $(pkg-config --libs pcl_common pcl_filters) -o "$WORK/sc-rank"
  # Use packaged pybind11 rather than upstream mutable master; local core remains locked.
  python - "$WORK/kiss/python/CMakeLists.txt" <<'PY'
import pathlib,re,sys
p=pathlib.Path(sys.argv[1]);s=p.read_text()
s,n=re.subn(r'FetchContent_Declare\(\s*pybind11.*?FetchContent_MakeAvailable\(pybind11\)', 'find_package(pybind11 CONFIG REQUIRED)',s,count=1,flags=re.S)
assert n==1;p.write_text(s)
PY
  git -C "$WORK/kiss" diff > "$OUT/kiss-compat.patch"
  CMAKE_ARGS="-DUSE_SYSTEM_TBB=ON -Dpybind11_DIR=$(python -m pybind11 --cmakedir)" python -m pip install --no-build-isolation "$WORK/kiss/python"
  stage=author-synthetic
  timeout 120 python "$WORK/kiss/python/examples/quickstart.py" | tee "$OUT/kiss-author-quickstart.txt"
  stage=synthetic
  /usr/bin/time -v -o "$OUT/time.txt" timeout 180 python "$HERE/smoke.py" sc-kiss "$OUT" "$WORK/sc-rank"
  ;;
bev)
  clone bev
  stage=dependencies
  python -m pip install 'torch==2.5.1' 'torchvision==0.20.1' --index-url https://download.pytorch.org/whl/cpu
  python -m pip install 'numpy==1.26.4' pillow
  stage=compat
  python - "$WORK/bev/REIN.py" <<'PY'
import pathlib,sys
p=pathlib.Path(sys.argv[1]);s=p.read_text()
assert s.count('.cuda()')==3 and 'self.rem = REM()' in s
# Strict checkpoint replaces every initial parameter; avoid pretrained download.
s=s.replace('.cuda()', '.to(x.device)').replace('self.rem = REM()', 'self.rem = REM(from_scratch=True)')
p.write_text(s)
PY
  git -C "$WORK/bev" diff > "$OUT/bev-cpu-compat.patch"
  stage=checkpoint-and-synthetic
  /usr/bin/time -v -o "$OUT/time.txt" timeout 240 python "$HERE/smoke.py" bev "$OUT" "$WORK/bev"
  ;;
*) echo "unknown method: $METHOD"; exit 3;;
esac
