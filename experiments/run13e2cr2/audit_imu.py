#!/usr/bin/env python3
"""Compare the HF IMU callback receipt stamps with the verified bag."""
import hashlib
import itertools
import json
import sqlite3
import sys
from pathlib import Path

IDS=('C00','C10','C01','C11')
COUNT=175191
PROJECTION={
    '/rtk/livox_lidar':'1feeb1278cb2bad9e647a8240be700dd31b419495908ed10f488b261de73fbf5',
    '/rtk/fixed':'c9420c6bdeb72ebf327dbf22b6a53894f3e2a0f5ccc098c890bf09fa854f9256',
    '/livox/imu':'2abdd74d3534439ed20fea8ae6797e7bfaaf2597abe2bf248444f909c85e085c',
}

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def prepare(bag, out):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    proof=json.loads((out/'source_projection_verification.json').read_text())
    assert proof['strict_pass']
    assert proof['source_and_converted_projection']['topic_sha256']==PROJECTION, 'R2 source projection differs from R'
    dbs=list(bag.glob('*.db3'))
    assert len(dbs)==1
    stamps=[]
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro', uri=True) as db:
        for (raw,) in db.execute("SELECT m.data FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/livox/imu' ORDER BY m.timestamp,m.id"):
            stamp=deserialize_message(raw, Imu).header.stamp
            stamps.append(stamp.sec*1000000000+stamp.nanosec)
    assert len(stamps)==COUNT and all(a<b for a,b in zip(stamps,stamps[1:]))
    (out/'imu_expected_ns.txt').write_text(''.join(f'{t}\n' for t in stamps))
    print('R2 verified expected IMU header stamps:',len(stamps))

def analyze(expected, actual, required=COUNT):
    mismatch=next((dict(index=i,expected_ns=a,received_ns=b) for i,(a,b) in enumerate(itertools.zip_longest(expected,actual)) if a!=b),None)
    monotonic=all(a<b for a,b in zip(actual,actual[1:]))
    return dict(expected_count=len(expected),received_count=len(actual),
                first_mismatch=mismatch,
                received_max_gap_ms=max((b-a for a,b in zip(actual,actual[1:])),default=0)/1e6,
                strictly_increasing=monotonic,
                exact_sequence_match=mismatch is None and len(expected)==required and monotonic)

def verify(out):
    ep=out/'imu_expected_ns.txt'
    expected=list(map(int,ep.read_text().splitlines()))
    assert len(expected)==COUNT
    result={}
    for v in IDS:
        p=out/v/'imu_received_ns.txt'
        try:
            actual=list(map(int,p.read_text().splitlines()))
            result[v]=analyze(expected,actual)
            result[v]['sha256']=digest(p)
        except (OSError,ValueError) as e:
            result[v]=dict(exact_sequence_match=False,error=str(e))
    summary=dict(expected_sha256=digest(ep),variants=result,all_pass=all(v['exact_sequence_match'] for v in result.values()))
    (out/'imu_delivery_audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    assert summary['all_pass'], 'R2 IMU delivery differs from verified source'

def selftest():
    e=[10,20,30]
    assert analyze(e,e,3)['exact_sequence_match']
    for a in ([10,30],[10,20,20,30],[20,10,30],[10,20],[10,20,30,40]):
        assert not analyze(e,a,3)['exact_sequence_match']
        assert analyze(e,a,3)['first_mismatch'] is not None
    assert not analyze([10,10],[10,10],2)['exact_sequence_match']
    print('receipt audit selftest passed')

if __name__=='__main__':
    if sys.argv[1]=='prepare':
        prepare(Path(sys.argv[2]),Path(sys.argv[3]))
    elif sys.argv[1]=='verify':
        verify(Path(sys.argv[2]))
    elif sys.argv[1]=='selftest':
        selftest()
    else:
        raise ValueError(sys.argv[1])
