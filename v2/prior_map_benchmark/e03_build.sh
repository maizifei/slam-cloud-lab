#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
work="$RUNNER_TEMP/pm"
mkdir -p "$work"
fetch_source() {
  local name="$1" rev="$2" dest="$work/$1"
  if [[ ! -d "$dest/.git" ]]; then git init -q "$dest"; fi
  git -C "$dest" fetch -q --depth=1 "https://github.com/koide3/$name.git" "$rev"
  git -C "$dest" checkout -q --detach FETCH_HEAD
  test "$(git -C "$dest" rev-parse HEAD)" = "$rev"
  echo "$name $rev"
}
fetch_source small_gicp a8f2a42d4e022d5afd0b815ee2e2acb7dd479519
fetch_source ndt_omp 5495fd9214945afcb4b35d5a1da385e405c52bf9
pkg-config --modversion pcl_registration
cxx=(g++ -std=c++17 -O2 -DNDEBUG -fopenmp -I"$work/small_gicp/include" -I"$work/ndt_omp/include")
read -ra cflags <<<"$(pkg-config --cflags pcl_registration pcl_io pcl_filters)"
read -ra libs <<<"$(pkg-config --libs pcl_registration pcl_io pcl_filters)"
pids=()
for f in small ndt e03_match; do
  echo "Compiling $f"
  "${cxx[@]}" "${cflags[@]}" -c "$f.cpp" -o "$work/$f.o" &
  pids+=("$!")
done
rc=0
for pid in "${pids[@]}"; do wait "$pid" || rc=1; done
test "$rc" = 0
"${cxx[@]}" "$work"/{small,e03_match,ndt}.o "${libs[@]}" -o "$work/match"
"$work/match" --self-test
sha256sum "$work/match"
