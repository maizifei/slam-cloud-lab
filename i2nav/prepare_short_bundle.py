#!/usr/bin/env python3
"""Slice verified D1 normalized ROS2 data into a small repeatable integration bundle.
125 s of all topics + an independent full-length GNSS-only bag.
Do not alter CDR payloads or timestamps. Truth is only copied for post-run evaluation.
"""
import collections, json, pathlib, shutil, sys
from rosbags.rosbag2 import Reader, Writer
from prepare_ros2 import target_store, verify_hashes, read_json, write_json, digest, POINT, IMU
src=pathlib.Path(sys.argv[1]); out=pathlib.Path(sys.argv[2])
assert not out.exists()
verify_hashes(src)
full=read_json(src/'conversion.json')
contract=read_json(src/'contract.json')
assert contract['sequence']=='building00'
assert full['counts']=={POINT:12442,IMU:248858,'/novatel/oem7/fix':1244,'/ublox/f9p/fix':1244}
base=full['start_ns']; stop=base+125_000_000_000
gps={contract['gps_primary_topic'],contract['gps_secondary_topic']}
out.mkdir()
typestore=target_store()
def emit(path,topics=None,stop_ns=None):
    counts=collections.Counter(); first={}; last={}
    with Reader(src/'bag') as r, Writer(path,version=9) as w:
        cs=[c for c in r.connections if topics is None or c.topic in topics]
        mapping={c.id:w.add_connection(c.topic,c.msgtype,typestore=typestore) for c in cs}
        for c,t,raw in r.messages(connections=cs,stop=stop_ns):
            w.write(mapping[c.id],t,raw)
            counts[c.topic]+=1;first.setdefault(c.topic,t);last[c.topic]=t
    with Reader(path) as r:
        got=collections.Counter()
        for c in r.connections:got[c.topic]+=c.msgcount
        assert got==counts,(got,counts)
        assert r.start_time==min(first.values()) and r.end_time==max(last.values())+1
        return {'counts':dict(counts),'first_ns':first,'last_ns':last,'start_ns':r.start_time,'end_ns':r.end_time,'bag_bytes':sum(p.stat().st_size for p in path.rglob('*') if p.is_file())}
short=emit(out/'bag',stop_ns=stop)
gnss=emit(out/'gnss_full',topics=gps)
assert short['start_ns']==base and short['end_ns']-base>=124_000_000_000
assert short['counts'][POINT]>=1200 and short['counts'][IMU]>=24800
assert all(short['counts'][k]>=120 and gnss['counts'][k]==full['counts'][k] for k in gps)
for n in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum','conversion.json'):
    shutil.copyfile(src/n,out/('full_conversion.json' if n=='conversion.json' else n))
contract.update({'bundle_kind':'short_integration_v1','sensor_window_s':125,'full_gnss_bag':'gnss_full','source_full_counts':full['counts'],'source_normalized_sha256':read_json(src/'sha256.json'),'truth_scope':'full sequence; compare only within trajectory overlap'})
write_json(out/'contract.json',contract)
write_json(out/'conversion.json',short)
write_json(out/'gnss_conversion.json',gnss)
(out/'SOURCE.md').write_text(
    '# i2Nav-Robot Building00 academic benchmark subset\n'
    'Source: https://github.com/i2Nav-WHU/i2Nav-Robot\n'
    'Official data and license: see upstream repository README and LICENSE (GPLv3; upstream states academic purposes only).\n'
    'Source link: https://1drv.ms/f/c/7da41598f6f07e02/EgJ-8PaYFaQggH3CBQAAAAABlmP45s_NHaBuLd3xXk04AA?e=sMNBhd\n'
    'Modified: normalized and sliced via i2nav/prepare_ros2.py and i2nav/prepare_short_bundle.py in maizifei/slam-cloud-lab. CDR payloads and timestamps of the normalized source are unchanged by slicing.\n'
    'Research test bundle only; 125 seconds of LiDAR/IMU + two GNSS streams and complete GNSS-only audit bag. Cite the i2Nav-Robot paper as requested by its authors.\n')
write_json(out/'sha256.json',{str(p.relative_to(out)):digest(p) for p in sorted(out.rglob('*')) if p.is_file()})
verify_hashes(out)
print('SHORT_BUNDLE',json.dumps(short),flush=True)
print('GNSS_FULL',json.dumps(gnss),flush=True)
