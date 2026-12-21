#!/usr/bin/env bash
# All operations that enumerate restricted directories run inside this root shell.
# Only the two offline worker accounts access the immutable inputs; the evaluator is root.
set -euo pipefail
[[ $(id -u) == 0 ]] || { echo "Run permission helper as root" >&2; exit 2; }
[[ $# -ge 2 ]] || exit 2
action=$1
root=$2
[[ "$root" == /tmp/v2-offline-yaw || "$root" == /tmp/v2-yaw-acl-preflight.* ]] || { echo "Unexpected experiment root" >&2; exit 2; }
[[ -d "$root" && ! -L "$root" ]] || exit 2
input="$root/input"
startup="$input/startup"
packets="$input/packets"
seed_results="$root/startup-results"
match_results="$root/results"
accounts() {
  for user in map-seed map-bench; do
    if ! id "$user" >/dev/null 2>&1; then
      useradd --create-home --shell /bin/bash "$user"
    fi
    getent group "$user" >/dev/null
  done
  [[ $(id -u map-seed) != $(id -u map-bench) ]]
  [[ $(id -u map-seed) != 0 && $(id -u map-bench) != 0 ]]
}
exact_files() {
  local dir=$1 want=$2
  [[ -d "$dir" && ! -L "$dir" ]]
  [[ $(find "$dir" -mindepth 1 -maxdepth 1 -printf '.' | wc -c) == "$want" ]]
  [[ $(find "$dir" -mindepth 1 -maxdepth 1 -type f -printf '.' | wc -c) == "$want" ]]
}
private_checks() {
  for user in map-seed map-bench; do
    runuser -u "$user" -- test ! -x "$root/private"
    runuser -u "$user" -- test ! -r "$root/private/historical.tum"
    runuser -u "$user" -- test ! -w "$input"
    runuser -u "$user" -- test ! -w "$input/map.pcd"
  done
  runuser -u map-seed -- test ! -x "$packets"
  runuser -u map-seed -- test ! -r "$packets/packets.txt"
  runuser -u map-seed -- test ! -r "$input/bounded.txt"
  runuser -u map-seed -- test ! -x "$match_results"
  runuser -u map-seed -- test -r "$startup/packets.txt"
  runuser -u map-seed -- test -r "$input/map.pcd"
  runuser -u map-seed -- test -r "$input/prior.txt"
  runuser -u map-seed -- test ! -w "$startup"
  runuser -u map-seed -- test ! -w "$startup/packets.txt"
  runuser -u map-bench -- test -r "$packets/packets.txt"
  runuser -u map-bench -- test -r "$input/prior.txt"
  runuser -u map-bench -- test -r "$input/bounded.txt"
  runuser -u map-bench -- test -r "$input/map.pcd"
  runuser -u map-bench -- test ! -w "$packets"
  runuser -u map-bench -- test ! -w "$packets/packets.txt"
  [[ $(runuser -u map-seed -- find "$startup" -maxdepth 1 -type f -name 'scan-*.pcd' -printf '.' | wc -c) == 5 ]]
  [[ $(runuser -u map-bench -- find "$packets" -maxdepth 1 -type f -name 'scan-*.pcd' -printf '.' | wc -c) == 59 ]]
}
case "$action" in
  prepare)
    accounts
    exact_files "$packets" 60
    exact_files "$startup" 6
    for f in "$input/map.pcd" "$input/prior.txt" "$input/bounded.txt"; do
      [[ -f "$f" && ! -L "$f" ]]
    done
    chmod 0755 "$root"
    chmod 0700 "$root/private"
    chown root:map-bench "$packets"
    find "$packets" -mindepth 1 -maxdepth 1 -type f -exec chown root:map-bench {} +
    find "$packets" -mindepth 1 -maxdepth 1 -type f -exec chmod 0440 {} +
    chmod 0550 "$packets"
    chown root:root "$startup"
    find "$startup" -mindepth 1 -maxdepth 1 -type f -exec chown root:root {} +
    find "$startup" -mindepth 1 -maxdepth 1 -type f -exec chmod 0444 {} +
    chmod 0555 "$startup"
    chown root:root "$input/map.pcd" "$input/prior.txt"
    chmod 0444 "$input/map.pcd" "$input/prior.txt"
    chown root:map-bench "$input/bounded.txt"
    chmod 0440 "$input/bounded.txt"
    install -d -o map-seed -g map-seed -m 0750 "$seed_results"
    install -d -o map-bench -g map-bench -m 0750 "$match_results"
    chown root:root "$input"
    chmod 0555 "$input"
    private_checks
    runuser -u map-seed -- test -w "$seed_results"
    runuser -u map-bench -- test -w "$match_results"
    runuser -u map-bench -- test ! -x "$seed_results"
    echo "PASS: exact 5/59 packet roles, map/prior immutable, bounded/holdout/history denied to seed worker"
    ;;
  seal)
    exact_files "$seed_results" 2
    [[ -s "$seed_results/yaw-seed.txt" && -s "$seed_results/yaw-search.json" ]]
    install -o root -g root -m 0444 "$seed_results/yaw-seed.txt" "$input/yaw.txt"
    chown root:root "$seed_results"
    find "$seed_results" -mindepth 1 -maxdepth 1 -type f -exec chown root:root {} +
    find "$seed_results" -mindepth 1 -maxdepth 1 -type f -exec chmod 0444 {} +
    chmod 0555 "$seed_results"
    private_checks
    runuser -u map-seed -- test ! -w "$seed_results"
    runuser -u map-bench -- test -r "$input/yaw.txt"
    runuser -u map-bench -- test ! -w "$input/yaw.txt"
    echo "PASS: startup result sealed, all three seeds immutable to matcher"
    ;;
  collect)
    [[ $# == 5 && "$3" == /* && "$4" =~ ^[0-9]+$ && "$5" =~ ^[0-9]+$ ]]
    dest=$3; uid=$4; gid=$5
    [[ -d "$dest" && ! -L "$dest" ]] || exit 2
    # Fixed file names avoid caller-side globbing, even if the run failed before
    # the matcher result directory was handed back to the runner.
    for f in prior.csv bounded.csv full_yaw.csv; do
      if [[ -f "$match_results/$f" && ! -L "$match_results/$f" ]]; then
        install -o "$uid" -g "$gid" -m 0644 "$match_results/$f" "$dest/$f"
      fi
    done
    for f in yaw-seed.txt yaw-search.json; do
      if [[ -f "$seed_results/$f" && ! -L "$seed_results/$f" ]]; then
        install -o "$uid" -g "$gid" -m 0644 "$seed_results/$f" "$dest/$f"
      fi
    done
    ;;
  *) echo "Unknown stage: $action" >&2; exit 2 ;;
esac
