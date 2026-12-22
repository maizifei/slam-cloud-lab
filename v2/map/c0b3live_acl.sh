#!/usr/bin/env bash
# Lock checkout boundary during unprivileged live worker execution. Mode 0700
# alone is insufficient if a newly allocated worker UID equals checkout owner.
set -euo pipefail
[[ $(id -u) == 0 ]] || { echo 'ACL guard requires container root' >&2; exit 2; }
workspace=$(realpath -e "$GITHUB_WORKSPACE")
[[ -d "$workspace" && "$workspace" != / && -n "${ROOT:-}" ]]
owner=$(stat -c '%u:%g' "$workspace"); mode=$(stat -c '%a' "$workspace")
echo "checkout original owner=$owner mode=$mode"
for role in map-seed map-bench; do
  echo "role=$role uid=$(id -u "$role") gid=$(id -g "$role")"
  [[ $(id -u "$role") != 0 ]]
done
restore() {
  status=$?
  trap - EXIT
  chown "$owner" "$workspace" && chmod "$mode" "$workspace" || { echo 'checkout restore failed' >&2; exit 2; }
  echo "checkout restored $(stat -c '%u:%g %a' "$workspace")"
  exit "$status"
}
trap restore EXIT
chown 0:0 "$workspace"
chmod 0700 "$workspace"
echo "checkout locked $(stat -c '%u:%g %a' "$workspace")"
[[ $(stat -c '%u:%g %a' "$workspace") == '0:0 700' ]]
deny() {
  local role=$1 op=$2 path=$3
  if runuser -u "$role" -- test "$op" "$path"; then
    echo "isolation violation: $role can $op $path" >&2; exit 2
  fi
  echo "PASS $role denied $op $path"
}
allow() {
  local role=$1 op=$2 path=$3
  if ! runuser -u "$role" -- test "$op" "$path"; then
    echo "isolation violation: $role cannot $op $path" >&2; exit 2
  fi
  echo "PASS $role allowed $op $path"
}
for role in map-seed map-bench; do
  deny "$role" -x "$workspace"
  deny "$role" -r "$workspace/v2/map/c0b3b2-l-startup.json"
  deny "$role" -r "$ROOT/code/v2/map/c0b3b2-l-startup.json"
  deny "$role" -x "$ROOT/private"
  deny "$role" -x "$ROOT/input/packets"
  allow "$role" -r "$ROOT/input/map.pcd"
done
allow map-seed -r "$ROOT/code/v2/map/yaw_search_fast.py"
allow map-seed -r "$ROOT/code/v2/map/a2b2b-request.json"
allow map-seed -r "$ROOT/input/startup/packets.txt"
deny map-bench -x "$ROOT/input/startup"
if [[ ${1:-} == --check ]]; then
  echo 'WORKSPACE_ACL_PREFLIGHT_PASS'
else
  [[ ${1:-} == -- && $# -gt 1 ]]; shift
  "$@"
fi
