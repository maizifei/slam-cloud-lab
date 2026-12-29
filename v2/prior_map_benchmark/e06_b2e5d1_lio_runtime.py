"""Reacquire exact full catalog; only CustomMsg and IMU; no seed/map/evaluator in LIO runtime."""
import sys,tempfile,sqlite3
from collections import Counter
from pathlib import Path
from e06_b2e5b_runtime import load_catalog,acquire,ingest,CATALOG_SHA,write,sha
def main(ds,catalog,rt,ev):
    m,data=load_catalog(ds,catalog);selected={'/livox/lidar','/livox/imu'}
    rt.mkdir(parents=True);ev.mkdir(parents=True,exist_ok=True);parts=[];counts=Counter()
    with tempfile.TemporaryDirectory(prefix='e5-lio-') as tmp,sqlite3.connect(rt/'tape.sqlite') as dst:
        dst.execute('CREATE TABLE packets(seq INTEGER PRIMARY KEY,topic TEXT NOT NULL,stamp_ns INTEGER NOT NULL,bag_ns INTEGER NOT NULL,data BLOB NOT NULL)')
        for i,lock in enumerate(m['query_source']):
            path=acquire(ds,Path(tmp),i,m);part=ingest(path,i,lock,m['topics'],[v for v in data if v[2]==i],selected,dst)
            parts.append(dict(source_part=i,db3_sha256=lock['db3_sha256'],**part));counts.update(part['counts']);path.unlink()
            print(ds,'verified source',i,part,flush=True)
    assert counts=={k:m['stream_summary'][k]['count'] for k in selected}
    result=dict(stage='E06-B2-E5-D1',dataset=ds,catalog_sha256=CATALOG_SHA[ds],sensor_index_sha256=m['sensor_index_sha256'],tape_sha256=sha(rt/'tape.sqlite'),counts=dict(counts),topics={k:m['topics'][k] for k in selected},
       source_parts=parts,map_access=False,seed_access=False,reference_access=False,formal_accuracy=False,promotion=False,rank_allowed=False)
    write(rt/'manifest.json',result);write(ev/'full-lio-source-manifest.json',result)
    assert set(p.name for p in rt.iterdir())=={'manifest.json','tape.sqlite'}
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
