"""Reconstruct only required original sensor streams from E5-A locked full catalog.
No evaluator or GT files downloaded; all source DB bytes + every catalog row verified.
"""
import csv,hashlib,json,shutil,sqlite3,struct,sys,tempfile
from collections import Counter
from pathlib import Path
from e06_b2e5a_catalog import inventory,sha
ROOT=Path(__file__).parent
CATALOG_SHA={'D03':'23c74cfda7680bdf65d42900dc7e085a46d1d8e4d490844fedc2af1e07f99c61','D04':'d638dbd1051c60da9fa58ac979a4cc8285082e53b735498edfe500ec52eabdd4'}
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def load_catalog(ds,catalog):
    assert sha(catalog/'manifest.json')==CATALOG_SHA[ds]
    m=read(catalog/'manifest.json');assert m['qualified_full_catalog'] and m['dataset']==ds and not m['reference_runtime_access']
    assert sha(catalog/'sensor-index.csv')==m['sensor_index_sha256'] and sha(catalog/'seed.json')==m['seed_sha256']
    with (catalog/'sensor-index.csv').open() as f:
        data=[(int(x['seq']),int(x['bag_ns']),int(x['source_part']),int(x['rowid']),x['topic'],int(x['stamp_ns']),int(x['payload_bytes'])) for x in csv.DictReader(f)]
    assert [v[0] for v in data]==list(range(len(data))) and [v[1:4] for v in data]==sorted(v[1:4] for v in data)
    assert dict(Counter(x[4] for x in data))=={k:v['count'] for k,v in m['stream_summary'].items()}
    return m,data
def ingest(src,part,lock,topics,expected,selected,dst):
    observed=sorted(inventory(src,part,lock,topics))
    assert observed==[v[1:] for v in expected],(part,'full source index mismatch')
    byid={x[3]:x for x in expected if x[4] in selected}
    n=Counter();h=hashlib.sha256()
    with sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        c.execute('PRAGMA trusted_schema=OFF')
        ids={i:t for i,t in c.execute('SELECT id,name FROM topics') if t in selected}
        for rowid,tid,arrival,b in c.execute('SELECT id,topic_id,timestamp,data FROM messages WHERE topic_id IN ('+','.join('?' for _ in ids)+') ORDER BY timestamp,id',tuple(ids)):
            seq,bag,ip,rid,topic,stamp,length=byid.pop(rowid)
            sec,ns=struct.unpack_from('<iI',b,4)
            assert (bag,topic,stamp,length)==(arrival,ids[tid],sec*10**9+ns,len(b))
            dst.execute('INSERT INTO packets VALUES(?,?,?,?,?)',(seq,topic,stamp,arrival,b));n[topic]+=1
            h.update(f'{seq}:{topic}:{stamp}:{arrival}\n'.encode());h.update(hashlib.sha256(b).digest())
    assert not byid;dst.commit();return dict(counts=dict(n),stream_sha256=h.hexdigest())
def acquire(ds,t,part,m):
    if ds=='D03':
        from bags import acquire,read as lockread
        lock=lockread('D03.json');root='https://huggingface.co/datasets/ASIG-Lab/JEPLO-Dataset/resolve/'+lock['revision']+'/'
        v=next(x for x in lock['files'] if x['path'].endswith('/EIL_Box_0.db3'));p=t/'EIL_Box.db3'
        a=acquire(root+v['path'],p,sha=v['lfs_sha']);assert a==m['raw_source_locks']['bag'];return p
    from hard01 import unpack
    return unpack(t,'ab'[part],m['raw_source_locks'])
def main(ds,catalog,consumer,rt,ev):
    m,data=load_catalog(ds,catalog);ci=read(consumer/'index.json')
    assert sha(consumer/'index.json')==m['consumer_index_sha256'] and ci['dataset']==ds
    assert sha(consumer/ci['map'])==m['map_sha256']
    selected={m['s1_cloud_topic'],'/livox/imu'}
    rt.mkdir(parents=True);ev.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(consumer/ci['map'],rt/'map.pcd');shutil.copyfile(catalog/'seed.json',rt/'seed.json')
    expected={k:v['count'] for k,v in m['stream_summary'].items() if k in selected}
    counts=Counter();parts=[]
    with tempfile.TemporaryDirectory(prefix='e5-full-runtime-') as tmp,sqlite3.connect(rt/'tape.sqlite') as dst:
        dst.execute('CREATE TABLE packets(seq INTEGER PRIMARY KEY,topic TEXT NOT NULL,stamp_ns INTEGER NOT NULL,bag_ns INTEGER NOT NULL,data BLOB NOT NULL)')
        # The exact bag order is encoded by global seq even when a part is materialized separately.
        for i,lock in enumerate(m['query_source']):
            path=acquire(ds,Path(tmp),i,m);part=ingest(path,i,lock,m['topics'],[v for v in data if v[2]==i],selected,dst)
            parts.append(dict(source_part=i,db3_sha256=lock['db3_sha256'],**part));counts.update(part['counts']);path.unlink()
            print(ds,'verified part',i,part,flush=True)
        assert counts==expected
    meta=dict(stage='E06-B2-E5-B',dataset=ds,catalog_sha256=CATALOG_SHA[ds],sensor_index_sha256=m['sensor_index_sha256'],
        map_sha256=m['map_sha256'],seed_sha256=m['seed_sha256'],tape_sha256=sha(rt/'tape.sqlite'),counts=dict(counts),
        topics={k:m['topics'][k] for k in selected},s1_cloud_topic=m['s1_cloud_topic'],source_parts=parts,
        selected_only=True,reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False)
    write(rt/'manifest.json',meta);shutil.copyfile(rt/'manifest.json',ev/'full-runtime-manifest.json')
    shutil.copyfile(rt/'seed.json',ev/'full-seed.json')
    print(ds,'full tape',meta,flush=True)
def verify_runtime(ds,rt):
    m=read(rt/'manifest.json')
    assert m['stage']=='E06-B2-E5-B' and m['dataset']==ds and m['catalog_sha256']==CATALOG_SHA[ds] and m['selected_only'] and not m['reference_access']
    assert set(m['topics'])=={m['s1_cloud_topic'],'/livox/imu'} and not m['formal_accuracy'] and not m['promotion']
    return m
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
