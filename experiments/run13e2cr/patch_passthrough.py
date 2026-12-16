"""Apply a fail-closed, SG2-specific converter patch. No core algorithm changes."""
from pathlib import Path
import sys

def replace_once(s, old, new):
    if s.count(old) != 1:
        raise ValueError(f'converter contract changed: {old!r}')
    return s.replace(old, new, 1)

p = Path(sys.argv[1])
s = p.read_text()
s = replace_once(s, 'import argparse, bisect, json, math, sqlite3, statistics, csv',
                 'import argparse, bisect, json, math, sqlite3, statistics, csv, hashlib, struct')
s = replace_once(s, '    byid={topics[n][0]:n for n in expected}',
    '''    # This experiment is limited to the unchanged SG2 full source projection.
    if not a.terminal_empty_gt or a.duration != 0:
        raise ValueError('source CDR passthrough requires full terminal-audited SG2')
    formats=dict(con.execute('select name,serialization_format from topics'))
    if any(formats[n]!='cdr' for n in expected):
        raise ValueError('source topics are not all CDR')
    byid={topics[n][0]:n for n in expected}
    projection={new:hashlib.sha256() for new,_,_ in remap.values()}
    samples={new:[] for new,_,_ in remap.values()}''')
s = replace_once(s, "    if imu_scale is None: raise ValueError(f'unknown IMU unit: {median}')",
    """    if imu_scale is None: raise ValueError(f'unknown IMU unit: {median}')
    if imu_scale != 1.0:
        raise ValueError('CDR passthrough forbidden when IMU must be rescaled')""")
s = replace_once(s, '        w.write(new,serialize_message(m),ts);written[n]+=1',
    '''        # Preserve the exact source payload only after existing type, time,
        # LiDAR integrity, GNSS matching and quality checks. The target class
        # has successfully deserialized every selected source message.
        # Sample the original serializer for diagnosis, never use its bytes.
        if len(samples[new])<3:
            first=serialize_message(m); second=serialize_message(m)
            samples[new].append(dict(timestamp_ns=ts,source_size=len(blob),
                serialized_size=len(first),source_sha256=hashlib.sha256(blob).hexdigest(),
                serialized_sha256=hashlib.sha256(first).hexdigest(),
                repeated_sha256=hashlib.sha256(second).hexdigest(),
                source_matches_serialized=blob==first,repeated_bytes_equal=first==second))
        for field in (new.encode(),typ.encode(),struct.pack('>q',ts),blob):
            projection[new].update(struct.pack('>Q',len(field)))
            projection[new].update(field)
        w.write(new,blob,ts);written[n]+=1''')
s = replace_once(s, "    if bad>max(5,counts['/gnss/fix']*.05):raise ValueError('GNSS quality matching too incomplete')",
    """    if bad>max(5,counts['/gnss/fix']*.05):raise ValueError('GNSS quality matching too incomplete')
    Path(a.evidence).with_name('source_projection.json').write_text(json.dumps({
        'policy':'validated-source-cdr-passthrough-v1',
        'counts':{new:written[n] for n,(new,_,_) in remap.items()},
        'topic_types':{new:typ for new,typ,_ in remap.values()},
        'topic_sha256':{new:h.hexdigest() for new,h in projection.items()},
        'serializer_samples':samples
    },indent=2))""")
compile(s,str(p),'exec')
p.write_text(s)
