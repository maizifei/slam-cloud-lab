#!/usr/bin/env python3
"""Only switch frozen player from fixed delay to observed paused graph readiness."""
import difflib
import hashlib
import json
from pathlib import Path
import shutil

H=Path(__file__).resolve().parent
p=Path('runner-generated/replay_migration.py')
s=p.read_text()
old=s
pairs=[
    ("'--clock','--delay','3','--disable-keyboard-controls'",
     "'--clock','--start-paused','--disable-keyboard-controls'"),
    ("            deadline=time.monotonic()+duration/rate+120",
     "            from paused_gate import wait_and_resume\n"
     "            wait_and_resume(node, processes, player, out, counts, imu, lidar, gnss)\n"
     "            replay_start=time.monotonic()\n"
     "            deadline=time.monotonic()+duration/rate+120"),
]
for a,b in pairs:
    assert s.count(a)==1,(a,s.count(a))
    s=s.replace(a,b,1)
reverse=s
for a,b in reversed(pairs):
    assert reverse.count(b)==1
    reverse=reverse.replace(b,a,1)
assert reverse==old
assert 'I2NAV_REFERENCE_DIR' not in s and 'truth_mid360_enu_flu.tum' not in s
assert "'--wait-for-all-acked','5000'" in s
compile(s,'paused_replay','exec')
q=p.with_name('replay_paused.py');q.write_text(s)
helper=p.with_name('paused_gate.py')
shutil.copyfile(H/'paused_gate.py',helper)
out=Path('evidence/candidate-build');out.mkdir(parents=True,exist_ok=True)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
(out/'paused-launcher-receipt.json').write_text(json.dumps(dict(
    original_sha256=sha(p),paused_sha256=sha(q),helper_sha256=sha(helper),
    only_transport_startup=True,reversible=True,promotion=False),indent=2)+'\n')
(out/'paused-launcher.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),
    fromfile='replay_migration.py',tofile='replay_paused.py')))
