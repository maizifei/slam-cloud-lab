#!/usr/bin/env bash
set -euo pipefail
umask 077
cfg=$(mktemp)
work=$(mktemp -d)
trap 'rm -f "$cfg"; rm -rf "$work"' EXIT
printf '%s\n' "$RCLONE_CONFIG_TEXT" > "$cfg"
unset RCLONE_CONFIG_TEXT
python3 - <<'PY'
import json,shutil
rows=json.load(open('report/source.json'))
assert shutil.disk_usage('.').free>sum(x['Size'] for x in rows)+20*1024**3
PY
rclone --config "$cfg" copy onedrive: "$work" --onedrive-drive-id '7DA41598F6F07E02' --onedrive-root-folder-id '7DA41598F6F07E02!1474' --files-from report/selected.txt --transfers 4 --stats 60s
"$RUNNER_TEMP/bagvenv/bin/python" - "$work" <<'PY'
import json,pathlib,sys,shutil,hashlib
from rosbags.rosbag1 import Reader,Writer
root=pathlib.Path(sys.argv[1]); dest=pathlib.Path('prepared'); dest.mkdir()
rows=json.load(open('report/source.json'))
for x in rows:
    p=root/x['Path']; assert p.stat().st_size==x['Size'],p
    if p.suffix!='.bag':
        q=dest/x['Path']; q.parent.mkdir(parents=True,exist_ok=True); shutil.copyfile(p,q)
p=next(root/x['Path'] for x in rows if x['Path'].endswith('.bag'))
required={'/livox/mid360/points','/livox/mid360/imu','/novatel/oem7/fix','/ublox/f9p/fix'}
with Reader(p) as r:
    chosen=[c for c in r.connections if c.topic in required]
    assert {c.topic for c in chosen}==required
    counts={}
    with Writer(dest/'sensors.bag') as w:
        mapping={c.id:w.add_connection(c.topic,c.msgtype,msgdef=c.msgdef.data,md5sum=c.digest) for c in chosen}
        for c,t,data in r.messages(connections=chosen):
            w.write(mapping[c.id],t,data)
            counts[c.topic]=counts.get(c.topic,0)+1
    assert all(counts.get(c.topic,0)==sum(k.msgcount for k in chosen if k.topic==c.topic) for c in chosen)
(dest/'source.json').write_bytes(pathlib.Path('report/source.json').read_bytes())
(dest/'counts.json').write_text(json.dumps(counts))
hashes={}
for p in dest.rglob('*'):
    if p.is_file():
        with p.open('rb') as f: hashes[str(p.relative_to(dest))]=hashlib.file_digest(f,'sha256').hexdigest()
(dest/'sha256.json').write_text(json.dumps(hashes))
PY
