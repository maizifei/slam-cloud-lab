"""E5-A full-length *catalog* and isolated evaluator. No large duplicate raw tape upload.
Replays must reacquire exact listed database bytes, and verify the ordered inventory.
"""
import csv,hashlib,json,sqlite3,struct,sys,tempfile,zipfile
from pathlib import Path
from collections import Counter
import numpy as np
from prepare import HERE,read
from e06_tape import sha
from bags import jeplo,gt_rows
from hard01 import unpack,acquire_one
from e06_b1_prepare import assoc
from e06_b2e5a_catalog import inventory,summarize_windows

STAGE='E06-B2-E5-A'
CLIP_NS=60_000_000_000
WINDOW_NS=120_000_000_000
BASE_MANIFEST={'D03':'f5592c5fd01eb7326ddeab134ed389e867ed5d14ae046b06836a913da668cfd3','D04':'b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'}

def write(p,obj):p.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
def csvwrite(p,header,rows):
    with p.open('w') as f:
        w=csv.writer(f);w.writerow(header);w.writerows(rows)
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))

def main(ds,consumer,clip,out):
    assert ds in BASE_MANIFEST
    a=read(HERE/'evidence/e06/A'/f'{ds}.json');m=read(clip/'manifest.json');ci=read(consumer/'index.json')
    assert sha(clip/'manifest.json')==BASE_MANIFEST[ds] and m['dataset']==ci['dataset']==ds
    assert sha(clip/'clouds.csv')==m['clouds_sha256'] and sha(clip/'reference.csv')==m['reference_sha256']
    assert a['qualified_source'] and sha(consumer/'index.json')==a['consumer_index_sha256']
    assert sha(consumer/ci['map'])==m['map_sha256']==a['geometry_map_sha256']
    topics=a['runtime_input_topics'];rec=[]
    rt=out/'catalog';ev=out/'evaluator';receipt=out/'receipt'
    for p in (rt,ev,receipt):p.mkdir(parents=True,exist_ok=True)
    try:
        with tempfile.TemporaryDirectory(prefix='e5-full-') as tmp:
            t=Path(tmp);raw={}
            if ds=='D03':
                paths,gt=jeplo('EIL_Box',t,raw);assert len(paths)==1
                rec.extend(inventory(paths[0],0,a['source_files'][0],topics))
            else:
                history=read(HERE/'evidence/hard01.json')
                gz=acquire_one(t,'gt.zip',history['gt.zip'])
                with zipfile.ZipFile(gz) as z:gt=gt_rows(z.read('gt/traj_lidar_outdoor_hard_01.txt'))
                raw={k:history[k] for k in ('gt.zip','outdoor_hard_01a.zip','outdoor_hard_01b.zip')}
                # Download/expand/verify one part at a time. Never upload raw DB copies.
                for i,part in enumerate(('a','b')):
                    f=unpack(t,part,history)
                    rec.extend(inventory(f,i,a['source_files'][i],topics));f.unlink()
        rec.sort(key=lambda v:(v[0],v[1],v[2]))
        counts=Counter(v[3] for v in rec)
        assert dict(counts)=={k:v['count'] for k,v in a['stream_summary'].items()}
        # Preserve original bag clock, deterministic source-part/row tie-break, no header rewrite.
        by={k:[] for k in topics}
        for v in rec:by[v[3]].append(v)
        for nm,r in by.items():
            assert all(y[4]>x[4] for x,y in zip(r,r[1:])),(nm,'cross-part header order')
        start=by['/livox/lidar'][0][4];stop=start+CLIP_NS;lid=m['s1_cloud_topic']
        assert start==m['clip_start_ns'] and stop==m['clip_stop_ns']
        clip_counts=Counter(v[3] for v in rec if start<=v[4]<stop)
        assert dict(clip_counts)==m['counts'],(clip_counts,m['counts'])
        scans=[(v[4],v[0]) for v in by[lid]]
        assert [(int(x['stamp_ns']),int(x['bag_ns'])) for x in csvrows(clip/'clouds.csv')]==[(s,b) for s,b in scans if start<=s<stop]
        assert len(gt)==a['reference_count']
        g=(np.array([x[0] for x in gt],dtype=np.int64),np.array([x[1] for x in gt]))
        assert np.all(np.diff(g[0])>0)
        references=[];seed=None
        for ts,arrival in scans:
            ref=assoc(g,ts,ds)
            if ref is None:continue
            p,gap=ref;references.append([ts,*p,gap])
            if seed is None and ts>=start+4_000_000_000:
                assert ts<=start+5_000_000_000
                seed=dict(dataset=ds,stamp_ns=ts,bag_ns=arrival,pose_xyzw=p,frame='map',base_frame='livox_frame',source='one reference-derived known seed at first qualified cloud after 4s',reference_gap_ns=gap,promotion=False)
        assert seed and len(references)>0
        # Original 60 s seed and evaluator rows must match exactly, no new seed based on later accuracy.
        write(rt/'seed.json',seed);assert sha(rt/'seed.json')==m['seed_sha256']
        csvwrite(ev/'reference.csv',['stamp_ns','x','y','z','qx','qy','qz','qw','reference_gap_ns'],references)
        csvwrite(ev/'clouds.csv',['stamp_ns','bag_ns'],scans)
        prefix=receipt/'clip-reference.csv'
        csvwrite(prefix,['stamp_ns','x','y','z','qx','qy','qz','qw','reference_gap_ns'],[v for v in references if start<=v[0]<stop])
        assert sha(prefix)==m['reference_sha256'];prefix.unlink()
        if ds=='D04':assert len(references)==len(scans)==5147
        csvwrite(rt/'sensor-index.csv',['seq','bag_ns','source_part','rowid','topic','stamp_ns','payload_bytes'],
            [(i,*v) for i,v in enumerate(rec)])
        # full scan windows are time-only diagnostics; they do not reset estimator or introduce new seeds.
        end=scans[-1][0]
        windows=summarize_windows([t for t,b in scans],[r[0] for r in references],scans[0][0],end,seed['stamp_ns'])
        stream_summary={}
        for nm,v in by.items():
            tt=np.array([r[4] for r in v],dtype=np.int64);dt=np.diff(tt)
            stream_summary[nm]=dict(count=len(v),first_ns=int(tt[0]),last_ns=int(tt[-1]),duration_s=float((tt[-1]-tt[0])*1e-9),
                header_gap_ms=[float(x) for x in np.percentile(dt*1e-6,[0,50,95,99,100])],source_part_counts=dict(Counter(x[1] for x in v)))
        it=np.array([v[4] for v in by['/livox/imu']],dtype=np.int64);st=np.array([s for s,b in scans],dtype=np.int64)
        idx=np.searchsorted(it,st);inside=(idx>0)&(idx<len(it));jj=idx[inside]
        summary=dict(stage=STAGE,dataset=ds,qualified_full_catalog=True,query_source=a['source_files'],raw_source_locks=raw,
            map_sha256=m['map_sha256'],consumer_run=52186048676,consumer_index_sha256=a['consumer_index_sha256'],clip_manifest_sha256=BASE_MANIFEST[ds],
            sensor_index_sha256=sha(rt/'sensor-index.csv'),seed_sha256=sha(rt/'seed.json'),stream_summary=stream_summary,topics=topics,s1_cloud_topic=lid,
            scan_count=len(scans),reference_count=len(references),postseed_scans=sum(t>seed['stamp_ns'] for t,b in scans),
            postseed_reference_epochs=sum(v[0]>seed['stamp_ns'] for v in references),
            reference_sha256=sha(ev/'reference.csv'),clouds_sha256=sha(ev/'clouds.csv'),first_scan_ns=scans[0][0],last_scan_ns=end,
            lidar_imu_bracket_inside=int(inside.sum()),lidar_imu_bracket_20ms=int((it[jj]-it[jj-1]<=20_000_000).sum()),
            source_order='bag_ns, source_part, original rowid; exact header and bag clocks preserved; at replay verify each source SHA and index row; no large raw upload',
            clip_prefix_byte_identical=True,one_seed_byte_identical=True,reference_runtime_access=False,
            reference_pose_frame_hypothesis='T_map_lidar, no alignment; same diagnostic assumption as B1',formal_accuracy=False,promotion=False,rank_allowed=False)
        # Runtime catalog deliberately contains only hashes and original sensor timestamps + one seed; not reference rows/windows.
        write(rt/'manifest.json',summary);write(ev/'manifest.json',summary)
        write(ev/'windows.json',windows);write(receipt/'result.json',dict(summary,windows=windows))
        print(ds,'full catalog',summary['scan_count'],summary['reference_count'],summary['postseed_reference_epochs'],stream_summary)
    except BaseException as exc:
        write(receipt/'failure.json',dict(stage=STAGE,dataset=ds,qualified_full_catalog=False,error_type=type(exc).__name__,message=str(exc),formal_accuracy=False,promotion=False))
        raise
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
