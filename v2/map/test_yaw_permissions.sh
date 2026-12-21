#!/usr/bin/env bash
# Ubuntu CI-only smoke test: real users, real DAC permissions, same helper as production.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
fixture=$(mktemp -d /tmp/v2-yaw-acl-preflight.XXXXXX)
trap 'sudo rm -rf -- "$fixture"' EXIT
mkdir -p "$fixture/input/packets" "$fixture/input/startup" "$fixture/private" "$fixture/collected"
touch "$fixture/private/historical.tum" "$fixture/input/map.pcd" "$fixture/input/prior.txt" "$fixture/input/bounded.txt" "$fixture/input/packets/packets.txt" "$fixture/input/startup/packets.txt"
for n in $(seq 0 58); do
  printf -v name 'scan-%04d.pcd' "$n"
  touch "$fixture/input/packets/$name"
  if (( n < 5 )); then touch "$fixture/input/startup/$name"; fi
done
sudo bash "$here/yaw_permissions.sh" prepare "$fixture"
# The exact original failure mode: the unprivileged shell cannot traverse
# the restricted holdout directory; root helper must not use its glob.
[[ ! -x "$fixture/input/packets" ]]
glob=("$fixture/input/packets/"*)
[[ ${#glob[@]} == 1 && "${glob[0]}" == "$fixture/input/packets/*" ]]
sudo -u map-seed -- env -i HOME=/home/map-seed PATH=/usr/bin:/bin bash -c 'printf "0 0 0 0 0 47.5\n" > "$1/yaw-seed.txt"; printf "{}\n" > "$1/yaw-search.json"' _ "$fixture/startup-results"
sudo bash "$here/yaw_permissions.sh" seal "$fixture"
sudo -u map-bench -- env -i HOME=/home/map-bench PATH=/usr/bin:/bin bash -c 'printf "fixture\n" > "$1/prior.csv"' _ "$fixture/results"
# Collect while results still have map-bench-only permissions (failure path).
sudo bash "$here/yaw_permissions.sh" collect "$fixture" "$fixture/collected" "$(id -u)" "$(id -g)"
test "$(cat "$fixture/collected/prior.csv")" = fixture
test -s "$fixture/collected/yaw-seed.txt"
test -s "$fixture/collected/yaw-search.json"
echo "PASS: preflight reproduced inaccessible glob, sealed startup result, recovered failure-path derived outputs"
