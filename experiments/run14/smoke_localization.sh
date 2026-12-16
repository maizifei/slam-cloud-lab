#!/usr/bin/env bash
set -euo pipefail
out="$(realpath evidence)/run14a"
mkdir -p "$out"
bin="$(ros2 pkg prefix super_lio)/lib/super_lio/relocation_node"
test -x "$bin"
ros2 pkg executables super_lio | tee "$out/executables.txt"
# Upstream prepends its compile-time source ROOT to save_map_dir.
mapdir=ws/src/super-lio/src/super_lio/run14-smoke-map
mkdir -p "$mapdir"
python3 - "$mapdir" "$out" <<'PY'
import pathlib,sys,yaml
m=pathlib.Path(sys.argv[1]); out=pathlib.Path(sys.argv[2])
points=[(x*.25,y*.25,0.,1.) for x in range(-8,9) for y in range(-8,9)]
header=f"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii\n"
(m/'valid.pcd').write_text(header+"".join(" ".join(map(str,p))+"\n" for p in points))
base=yaml.safe_load(open("config/rtk_slam/super_lio.yaml"))
p=base["/**"]["ros__parameters"]
p.update(yaml.safe_load(open("config/localization/rtk_slam_reloc_overlay.yaml")))
for kind in ("valid","missing"):
    p["lio.map.map_name"]=kind+".pcd"
    (out/(kind+".yaml")).write_text(yaml.safe_dump(base))
PY
sha256sum "$mapdir/valid.pcd" > "$out/synthetic-map.sha256"
export ROS_DOMAIN_ID=64 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
# Missing map must fail (not just timeout).
set +e
timeout --kill-after=3s 15s "$bin" --ros-args --params-file "$out/missing.yaml" > "$out/missing-map.log" 2>&1
rc=$?
set -e
echo "$rc" > "$out/missing-map.exit"
test "$rc" -eq 1
grep -F 'Relocalization requires a readable PCD map' "$out/missing-map.log"
"$bin" --ros-args --params-file "$out/valid.yaml" > "$out/valid-map.log" 2>&1 &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true' EXIT
ok=0
for i in $(seq 1 30); do
  kill -0 "$pid"
  if grep -Fq 'Map init success' "$out/valid-map.log"; then ok=1; break; fi
  sleep 1
done
test "$ok" -eq 1
kill -0 "$pid"
kill -TERM "$pid"
for i in $(seq 1 10); do
  kill -0 "$pid" 2>/dev/null || break
  sleep 1
done
if kill -0 "$pid" 2>/dev/null; then kill -KILL "$pid"; exit 1; fi
wait "$pid" || true
trap - EXIT
printf '{"missing_map_rejected":true,"valid_map_loaded":true,"sensor_replay":false,"accuracy_measured":false}\n' > "$out/smoke.json"
