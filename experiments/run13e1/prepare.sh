#!/usr/bin/env bash
set -euo pipefail
case "$SEQUENCE" in construction_seq1|construction_seq2|stadtgarten_seq1|stadtgarten_seq2) ;; *) exit 2;; esac
out="evidence/run13e1/$SEQUENCE"
mkdir -p "$out" data
test ! -e data/source.db3 && test ! -e data/converted
# reserve 12 GiB; pre-download check, then estimate actual selected SQLite blobs.
reserve=$((12*1024*1024*1024))
free_bytes(){ df -B1 --output=avail . | tail -1 | tr -d ' '; }
test "$(free_bytes)" -ge "$((DATASET_SIZE+reserve))" || { echo "::error::Insufficient disk for source plus reserve"; exit 1; }
printf '%s\n' "$DATASET_REVISION $DATASET_SHA256 $DATASET_SIZE $SEQUENCE" | tee "$out/dataset_manifest.txt"
curl --fail --location --retry 3 --max-time 3600 --max-filesize "$DATASET_SIZE" -o data/source.db3 "https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/resolve/$DATASET_REVISION/ros2/$SEQUENCE/$SEQUENCE.db3"
test "$(stat -c%s data/source.db3)" = "$DATASET_SIZE"
echo "$DATASET_SHA256  data/source.db3" | sha256sum -c -
sha256sum data/source.db3 > "$out/dataset.sha256"
df -h . | tee "$out/disk-after-download.txt"
# Sum selected payload sizes without copying camera images. Add generous SQLite/index overhead and reserve.
python3 - "$out" "$reserve" <<'PY'
import sqlite3, pathlib, json, shutil, sys
p=pathlib.Path(sys.argv[1]); reserve=int(sys.argv[2])
with sqlite3.connect('file:data/source.db3?mode=ro',uri=True) as c:
    rows=c.execute("SELECT t.name,count(*),coalesce(sum(length(m.data)),0) FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN ('/livox/lidar','/livox/imu','/gnss/fix') GROUP BY t.name").fetchall()
assert len(rows)==3 and all(n>0 for _,n,_ in rows),rows
payload=sum(row[2] for row in rows);need=(payload*3)//2+2*1024**3
avail=shutil.disk_usage('.').free
d={'topics':rows,'payload_bytes':payload,'conversion_budget_bytes':need,'available_bytes':avail,'reserve_bytes':reserve}
(p/'disk-budget.json').write_text(json.dumps(d,indent=2));print(d)
assert avail>=need+reserve,'Insufficient disk for conversion; no partial replay'
PY
# Monitor actual filesystem reserve during conversion; avoid runner ENOSPC.
extra=()
if [[ "$SEQUENCE" == "stadtgarten_seq2" ]]; then
    extra=(--allow-invalid-lidar --terminal-empty-gt "data/eval/ground_truth/$SEQUENCE.csv")
fi
python3 scripts/convert_bag.py data/source.db3 "data/eval/data/$SEQUENCE/rtk.txt" data/converted --duration 0 "${extra[@]}" --evidence "$out/conversion.json" &
pid=$!
trap 'kill "$pid" 2>/dev/null || true' EXIT
while kill -0 "$pid" 2>/dev/null; do
  if [ "$(free_bytes)" -lt "$reserve" ]; then
    echo "::error::Conversion disk reserve breached"; kill "$pid" 2>/dev/null || true; wait "$pid" || true; exit 1
  fi
  sleep 3
done
wait "$pid"
trap - EXIT
test -f data/converted/metadata.yaml
python3 - "$out/conversion.json" "$SEQUENCE" <<'PY2'
import json,sys
d=json.load(open(sys.argv[1]))
seq=sys.argv[2]
expected={'construction_seq2':5878,'construction_seq1':7286,'stadtgarten_seq1':15795,'stadtgarten_seq2':8643}
assert d['written']['/livox/lidar']==expected[seq],d
assert d['written']['/livox/lidar']+d['invalid_lidar_count']==d['input']['/livox/lidar'],d
if seq=='stadtgarten_seq2':
    assert d['input']['/livox/lidar']==9216 and d['terminal_empty_audit']['classified'] and d['terminal_empty_audit']['count']==573,d
else:
    assert d['invalid_lidar_count']==0,d
assert d['terminal_empty_audit']['interior_pass'],d
PY2
cp data/converted/metadata.yaml "$out/converted-metadata.yaml"
python3 experiments/run13e1/audit_rate.py "data/eval/data/$SEQUENCE/rtk.txt" "$out"
rm -f data/source.db3
df -h . | tee "$out/disk-after-conversion.txt"
du -sh data/converted | tee "$out/converted-size.txt"
