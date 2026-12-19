#!/usr/bin/env bash
set -euo pipefail
umask 077
cfg=$(mktemp)
trap 'rm -f "$cfg"' EXIT
test -n "$RCLONE_CONFIG_TEXT"
printf '%s\n' "$RCLONE_CONFIG_TEXT" > "$cfg"
unset RCLONE_CONFIG_TEXT
mkdir -p report
rclone --config "$cfg" lsjson onedrive: --onedrive-drive-id '7DA41598F6F07E02' --onedrive-root-folder-id '7DA41598F6F07E02!1474' --recursive > report/manifest.json
python3 - <<'PY'
import json,os,pathlib,hashlib
seq='building00'
rows=[x for x in json.load(open('report/manifest.json')) if not x['IsDir'] and (x['Path'].startswith(seq+'/') or x['Path']=='calibration.yaml')]
assert sum(x['Path'].endswith('.bag') for x in rows)==1
pathlib.Path('report/selected.txt').write_text(''.join(x['Path']+'\n' for x in rows))
pathlib.Path('report/source.json').write_text(json.dumps(sorted(rows,key=lambda x:x['Path']),sort_keys=True))
PY
