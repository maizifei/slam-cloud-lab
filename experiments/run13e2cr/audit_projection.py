"""Prove exact source projection equals the converted bag, independent of writer."""
import hashlib
import json
import sqlite3
import struct
import sys
from pathlib import Path

POLICY = 'validated-source-cdr-passthrough-v1'
COUNTS = {'/rtk/livox_lidar':8643,'/rtk/fixed':3541,'/livox/imu':175191}
TYPES = {'/rtk/livox_lidar':'livox_ros_driver2/msg/CustomMsg',
         '/rtk/fixed':'sensor_msgs/msg/NavSatFix','/livox/imu':'sensor_msgs/msg/Imu'}
SOURCE_SHA = 'd303eeaa773ae1606ddbefb38c509009d9ef9c81a7d4bc6b68869db4287d27e2'
OLD_E2B = '3e38bc3f544c3faa38ad3c693845e67587b8b9c8b33a35353be8d85ea244a600'
FAILED_E2C = '59e463c5a1e9469419d3fc94875a500e19effcb42941d5b7bd29b92ec40f4612'

def verify_db(bag, src):
    dbs=list(Path(bag).glob('*.db3'))
    assert len(dbs)==1, dbs
    h={name:hashlib.sha256() for name in TYPES}
    counts={name:0 for name in TYPES}
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro',uri=True) as c:
        actual=c.execute('SELECT name,type,serialization_format FROM topics').fetchall()
        assert len(actual)==len(TYPES) and dict((n,t) for n,t,_ in actual)==TYPES and all(f=='cdr' for _,_,f in actual),actual
        for name,typ,ts,blob in c.execute('SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id ORDER BY m.timestamp,m.id'):
            counts[name]+=1
            for field in (name.encode(),typ.encode(),struct.pack('>q',ts),blob):
                h[name].update(struct.pack('>Q',len(field)))
                h[name].update(field)
    digest={name:v.hexdigest() for name,v in h.items()}
    assert src['policy']==POLICY
    assert src['topic_types']==TYPES and src['counts']==counts==COUNTS, (src['counts'],counts)
    assert src['topic_sha256']==digest, 'selected source CDR and converted DB3 payloads differ'
    return dict(counts=counts, topic_types=TYPES, topic_sha256=digest)

def read(p):
    return json.loads(Path(p).read_text())

def without_hash(d):
    return {k:v for k,v in d.items() if k!='logical_sha256'}

def audit(bag, preparation, new_audit, old_root, failed_root, output):
    prep=Path(preparation); old=Path(old_root); failed=Path(failed_root)
    seq='stadtgarten_seq2'
    src=read(prep/'source_projection.json')
    observed=verify_db(bag,src)
    assert (prep/'dataset.sha256').read_text().split()[0]==SOURCE_SHA
    c=read(prep/'conversion.json')
    assert c['imu_scale_to_si']==1.0 and c['gnss_unmatched']==0
    assert c['terminal_empty_audit']['classified'] and c['terminal_empty_audit']['count']==573
    assert c['terminal_empty_audit']['interior_invalid_count']==0 and c['terminal_empty_audit']['interior_pass']
    a=read(old/'run13e2b'/seq/'association_input.json')
    b=read(failed/'run13e2c'/seq/'association_input.json')
    n=read(new_audit)
    assert a['logical_sha256']==OLD_E2B and b['logical_sha256']==FAILED_E2C
    assert without_hash(a)==without_hash(b)==without_hash(n)
    assert n['counts']==COUNTS
    assert n['imu_bag_timestamp_intervals_ms']['over_10ms']==0 and n['imu_header_intervals_ms']['over_10ms']==0
    assert n['imu_header_intervals_ms']['nonmonotonic']==0 and n['imu_header_intervals_ms']['n']==COUNTS['/livox/imu']-1
    # These five content/statistics evidence files must remain identical.
    # Storage metadata is not a cross-conversion byte-identity contract.
    checked={}
    for name in ('dataset_manifest.txt','dataset.sha256','conversion.json','native_rate_audit.json','invalid_lidar_frames.jsonl'):
        previous=old/'run13e1'/seq/name
        failure=failed/'run13e1'/seq/name
        assert (prep/name).read_bytes()==previous.read_bytes()==failure.read_bytes(), f'changed evidence: {name}'
        checked[name]=hashlib.sha256((prep/name).read_bytes()).hexdigest()
    # Compare semantic metadata (counts/types/start/duration), not incidental storage counters.
    import yaml
    def metadata(path):
        m=yaml.safe_load(path.read_text())['rosbag2_bagfile_information']
        return dict(storage=m['storage_identifier'],duration=m['duration'],starting_time=m['starting_time'],
                    message_count=m['message_count'],topics={v['topic_metadata']['name']:(v['topic_metadata']['type'],v['topic_metadata']['serialization_format'],v['message_count']) for v in m['topics_with_message_count']})
    m=metadata(prep/'converted-metadata.yaml')
    assert m==metadata(old/'run13e1'/seq/'converted-metadata.yaml')==metadata(failed/'run13e1'/seq/'converted-metadata.yaml')
    assert m['message_count']==sum(COUNTS.values()) and m['topics']=={k:(TYPES[k],'cdr',v) for k,v in COUNTS.items()}
    report=dict(strict_pass=True,source_sha256=SOURCE_SHA,proof='Exact selected source CDR projection matches independently read DB3 per topic, including timestamps and target metadata',
                source_and_converted_projection=observed,verified_evidence_sha256=checked,semantic_metadata_equal=True,
                e2b_legacy_cdr_sha256=OLD_E2B,failed_e2c_legacy_cdr_sha256=FAILED_E2C,
                current_cdr_sha256=n['logical_sha256'],historical_message_equivalence='unknown; legacy converted DB3 not retained',
                historical_metrics_use='descriptive only; fresh C00/C10/C01/C11 paired on one verified bag')
    out=Path(output);out.write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__':
    audit(*sys.argv[1:])
