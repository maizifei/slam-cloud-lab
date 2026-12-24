"""Private candidate bundle staging; not a registered V2 bundle."""
import csv,json,hashlib,os
from pathlib import Path
from lio_candidate import convert
def build(db,pose,root,receipts):
    root.mkdir(mode=0o700)
    sensors=root/'sensors'; sensors.mkdir()
    reference=root/'reference'; reference.mkdir(mode=0o700)
    conversion=convert(db,sensors/'bag')
    with pose.open() as src,(reference/'trajectory.tum').open('w') as dst:
        rows=csv.DictReader(src)
        n=0
        for row in rows:
            dst.write(' '.join(row[k] for k in ('timestamp','x','y','z','qx','qy','qz','qw'))+'\n')
            n+=1
    if n!=conversion['counts']['/livox/lidar']: raise ValueError('reference count')
    calibration=dict(verified=False,lidar_imu_transform=None,imu_acceleration_unit='m/s^2',imu_scale_candidate=9.80665,pose_frame_verified=False)
    for name,value in [('calibration.json',calibration),('conversion.json',conversion),('source-receipt.json',receipts)]:
        (root/name).write_text(json.dumps(value,indent=2))
    def digest(p):
        with p.open('rb') as f: return hashlib.file_digest(f,'sha256').hexdigest()
    members={str(p.relative_to(root)):dict(bytes=p.stat().st_size,sha256=digest(p)) for p in sorted(root.rglob('*')) if p.is_file()}
    manifest=dict(status='candidate_only',sequence='library_day_fwd_03',roles={'lidar':'/livox/lidar','imu':'/livox/imu'},counts=conversion['counts'],reference_scope='dataset_provided_unverified_independence',reference_stamp='scan_end',members=members,promotion=False)
    (root/'bundle-manifest.json').write_text(json.dumps(manifest,indent=2))
    for name,info in members.items():
        p=root/name
        if p.stat().st_size!=info['bytes'] or digest(p)!=info['sha256']: raise ValueError('readback hash mismatch')
    return dict(candidate_manifest=manifest,hash_readback_pass=True,reference_count=n,calibration_verified=False,runner_isolation_verified=False,common_verifier_pass=False)
