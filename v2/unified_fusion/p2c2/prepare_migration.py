#!/usr/bin/env python3
"""Use the qualified C1 replay launcher, adding only trace/reliable-player transport for common HF."""
import hashlib,json
from pathlib import Path
p=Path('runner-generated/replay_candidate.py')
s=p.read_text()
def once(a,b):
    global s
    assert s.count(a)==1,(a,s.count(a))
    s=s.replace(a,b,1)
# The archived runtime contains an installed copy; verify it is the P2-A source byte-for-byte.
old_config="ws/src/super-lio/src/super_lio/config/livox_360.yaml"
installed_config="ws/install/super_lio/share/super_lio/config/livox_360.yaml"
expected_config_sha="fc8ac1871ae86d56fdb3eafe2a13d89a1e97651edb6fffdf5b927061e5c9d30e"
assert hashlib.sha256(Path(installed_config).read_bytes()).hexdigest()==expected_config_sha
once(old_config,installed_config)
once("processes=[];player=None;", """# Common HF and Super-LIO use reliable bag QoS and record actual callback stamps.
qos_path=out/'common_sensor_qos.yaml'
qos={topic:{'history':'keep_last','depth':depth,'reliability':'reliable','durability':'volatile'} for topic,depth in ((imu,512),(lidar,20),(gnss,100))}
qos_path.write_text(yaml.safe_dump(qos))
os.environ['HF_E2CR2_IMU_TRACE']=str(out/'imu_received_ns.txt')
os.environ['HF_E2CR2R2_TRACE_DIR']=str(out)
processes=[];player=None;""")
once("'--disable-keyboard-controls','--topics',lidar,imu,gnss",
     "'--disable-keyboard-controls','--wait-for-all-acked','5000','--qos-profile-overrides-path',str(qos_path),'--topics',lidar,imu,gnss")
once("'graph': 'unchanged RTK-SLAM HF core baseline; QR; no alignment hold'","'graph': 'P2-C2 common HF strict OEM7 association; 200Hz/stride5 QR zero-delay baseline no Hold'")
assert 'I2NAV_REFERENCE_DIR' not in s and 'truth_mid360_enu_flu.tum' not in s
compile(s,'p2c2-replay','exec')
q=p.with_name('replay_migration.py');q.write_text(s)
out=Path('evidence/candidate-build');out.mkdir(parents=True,exist_ok=True)
(out/'migration-launcher.json').write_text(json.dumps(dict(c1_launcher_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),migration_launcher_sha256=hashlib.sha256(q.read_bytes()).hexdigest(),changed='same frozen installed config + common HF trace env + reliable sensor QoS + documented graph identity',super_lio_config_sha256=expected_config_sha,reference_isolated=True),indent=2)+'\n')
