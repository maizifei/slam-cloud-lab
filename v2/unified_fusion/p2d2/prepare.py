#!/usr/bin/env python3
"""Acquire pinned files and normalize exactly the prior sensor contract, privately."""
import json, os, subprocess, sys, hashlib
from pathlib import Path
HERE=Path(__file__).resolve().parent
from shutil import copyfile
scene,history,private,view,evidence=sys.argv[1:]
history,private,view,evidence=map(Path,(history,private,view,evidence))
cfg=json.loads((HERE/'cases.json').read_text());c=cfg['cases'][scene]
sys.path[:0]=[str(history/'v2/data/plugins'),str(history/'v2/data/mag4d')]
import gdrive,gnss_normalizer,contract_loader
private.mkdir(mode=0o700);view.mkdir(mode=0o755)
paths=gdrive.acquire(cfg['source'],c['locks'],private/'download',os.environ.pop('RCLONE_SECRET'),lambda a: (evidence/'source-receipt.json').write_text(json.dumps(a,indent=2)))
seq=c['sequence']; db=paths[f'bags/{seq}/{seq}_0.db3'];pose=paths[f'poses/{seq}.csv']
a=gnss_normalizer.convert(db,view/'sensors');assert a['counts']==c['counts']
_,docs=contract_loader.load(history/'v2/data/mag4d')
cal=dict(lidar_imu_transform=docs['calibration-source.json']['T_imu_lidar'],imu_acceleration_unit='m/s^2',gnss_lever_arm_m=None,verified=False)
(view/'calibration.json').write_text(json.dumps(cal))
copyfile(pose,private/'reference.csv')
db.unlink() # immutable receipt retained; avoid holding two large point-cloud stores
p=view/'sensors/sensors.db3'
if not p.exists():
 p,=list((view/'sensors').glob('*.db3'))
with p.open('rb') as f:h=hashlib.file_digest(f,'sha256').hexdigest()
(evidence/'normalization.json').write_text(json.dumps(dict(scene=scene,contract_fingerprint=contract_loader.fingerprint(history/'v2/data/mag4d'),normalization=a,db_sha256=h,historical_db_byte_equal=h==c['historical_bundle_hashes']['sensors/sensors.db3'],formal_admission=False),indent=2))
