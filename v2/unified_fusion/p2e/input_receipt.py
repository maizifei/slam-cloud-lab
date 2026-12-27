#!/usr/bin/env python3
"""Two historical i2Nav public manifest formats, without rewriting either one.
Verify cold-qualified hashes, public calibration, private reference, immutable
sensor envelope and canonical serialized message tape. Fail closed on extras.
"""
import hashlib,json,sqlite3,struct
from collections import Counter
from pathlib import Path

def read(p):return json.loads(Path(p).read_text())
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def collect(root,sequence,route):
    root=Path(root);view=root/'runner-input';m=read(view/'input-manifest.json')
    assert m['dataset']=='i2nav-robot' and m['sequence']==sequence
    paths={'sensors/bag.db3','sensors/metadata.yaml','calibration.json'}
    assert set(str(p.relative_to(view)) for p in view.rglob('*') if p.is_file())==paths|{'input-manifest.json'}
    assert not any(p.is_symlink() for p in view.rglob('*'))
    if route=='c3':
        assert 'files' not in m
        private=root/'runner-store'/sequence
        b=read(private/'bundle-manifest.json');locked=read(root/'conversion-evidence/sha256.json')
        assert b['input']==m and b['files']==locked
        assert set(locked)=={'bag/bag.db3','bag/metadata.yaml','conversion.json','contract.json','truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum'}
        assert all(sha(root/'conversion-evidence'/f)==locked[f] for f in ('conversion.json','contract.json'))
        cal=read(root/'conversion-evidence/contract.json')
        expected={k:cal[k] for k in ('T_I_L','T_A_L','T_A_I','gnss_lever_I_m')}
        assert expected==read(view/'calibration.json')==read(private/'calibration.json')
        files={'sensors/bag.db3':locked['bag/bag.db3'],'sensors/metadata.yaml':locked['bag/metadata.yaml'],'calibration.json':sha(private/'calibration.json')}
        refs={f:locked[f] for f in ('truth_mid360_enu_flu.tum','truth_adis_ned_unix.tum')}
    elif route=='historical_cas':
        assert set(m['files'])==paths
        private=root/'runner-store'/m['contract_key']
        b=read(private/'bundle-manifest.json')
        files=m['files'];assert all(b['files'][f]==h for f,h in files.items())
        refs={f.removeprefix('reference/'):h for f,h in b['files'].items() if f.startswith('reference/')}
        assert 'truth_mid360_enu_flu.tum' in refs
    else:raise ValueError(route)
    assert all(sha(view/f)==h for f,h in files.items()),'consumer file hash mismatch'
    assert all(sha(private/'reference'/f)==h for f,h in refs.items()),'reference hash mismatch'
    return dict(schema='i2nav-sensor-envelope-v1',route=route,sequence=sequence,public_manifest_sha256=sha(view/'input-manifest.json'),private_manifest_sha256=sha(private/'bundle-manifest.json'),files=files,reference_hashes=refs,topic_inventory=m['topic_inventory'],private_reference_separate=True)
def canonical(root,envelope):
    p=Path(root)/'runner-input/sensors/bag.db3'
    def field(h,b):h.update(struct.pack('>Q',len(b)));h.update(b)
    def new():
        h=hashlib.sha256();field(h,b'rosbag2-sqlite-cdr-tape-v1');return h
    total=new();cnt=Counter();first={};last={}
    with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        topics={}
        for i,n,t,f in db.execute('SELECT id,name,type,serialization_format FROM topics ORDER BY name'):
            assert n not in [x[0] for x in topics.values()] and f=='cdr';topics[i]=(n,t,f)
        hs={i:new() for i in topics};inv=envelope['topic_inventory']
        assert set(n for n,_,_ in topics.values())==set(inv)
        for i,t,d in db.execute('SELECT topic_id,timestamp,data FROM messages ORDER BY timestamp,id'):
            n,typ,fmt=topics[i]
            head=json.dumps([n,typ,fmt,t],ensure_ascii=False,separators=(',',':')).encode()
            for h in (total,hs[i]):field(h,head);field(h,d)
            cnt[i]+=1;first.setdefault(i,t);last[i]=t
        assert all(cnt[i]==inv[topics[i][0]]['count'] for i in topics)
        # Record-time span is authoritative on the DB; C3 source sidecar timestamps
        # may be header times, so retain both without asserting their equivalence.
        return dict(schema='rosbag2-sqlite-cdr-tape-v1',physical_sha256=envelope['files']['sensors/bag.db3'],ordered_cdr_sha256=total.hexdigest(),topics={topics[i][0]:dict(type=topics[i][1],count=cnt[i],first_record_ns=first[i],last_record_ns=last[i],cdr_sha256=hs[i].hexdigest()) for i in topics},historical_cdr_identity_reconstructed_from_exact_physical_payload=True)
def before(root,sequence,route):
    e=collect(root,sequence,route);return dict(envelope=e,canonical=canonical(root,e))
def verify(root,sequence,route,prior):
    return collect(root,sequence,route)==prior['envelope']
