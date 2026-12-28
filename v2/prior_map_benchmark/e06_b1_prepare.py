"""Construct exact first-header 60s tape, one initialization certificate and separate evaluator.
Runtime receives no reference tape. All timestamps are original integer nanoseconds.
"""
import csv,hashlib,json,sqlite3,sys,tempfile,zipfile,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from controlled import head
from prepare import HERE,read
from e06_tape import sha
from bags import jeplo,gt_rows
from hard01 import unpack,acquire_one
Q=read(HERE/'e06-a-request.json')
def assoc(gt,t,ds):
    ts,vs=gt
    i=int(np.searchsorted(ts,t))
    if ds=='D04':
        j=min([x for x in [i-1,i] if 0<=x<len(ts)],key=lambda x:abs(int(ts[x])-t))
        if abs(int(ts[j])-t)>1000:return None
        p=vs[j].copy(); gap=abs(int(ts[j])-t)
    else:
        if i<len(ts) and ts[i]==t:p=vs[i].copy();gap=0
        elif i==0 or i==len(ts) or ts[i]-ts[i-1]>30000000:return None
        else:
            gap=int(ts[i]-ts[i-1]);a=(t-int(ts[i-1]))/gap
            p=np.r_[(1-a)*vs[i-1,:3]+a*vs[i,:3],Slerp([0,1],Rotation.from_quat(vs[i-1:i+1,3:]))([a]).as_quat()[0]]
    assert np.isfinite(p).all() and abs(np.linalg.norm(p[3:])-1)<.02
    p[3:]/=np.linalg.norm(p[3:]);return p.tolist(),int(gap)

def main(ds,consumer,out):
    a=read(HERE/'evidence/e06/A'/f'{ds}.json');cfg=Q['data'][ds];ci=read(consumer/'index.json')
    assert a['qualified_source'] and not a['reference_runtime_access'] and ci['dataset']==ds
    assert sha(consumer/'index.json')==a['consumer_index_sha256'] and sha(consumer/ci['map'])==cfg['map_sha256']
    runtime=out/'runtime';ev=out/'evaluator';runtime.mkdir(parents=True);ev.mkdir()
    shutil.copyfile(consumer/ci['map'],runtime/'map.pcd')
    with tempfile.TemporaryDirectory(prefix='e06-clip-') as t:
        t=Path(t)
        if ds=='D03':paths,gt=jeplo('EIL_Box',t,{})
        else:
            locks=read(HERE/'evidence/hard01.json');paths=[unpack(t,'a',locks)]
            z=acquire_one(t,'gt.zip',locks['gt.zip'])
            with zipfile.ZipFile(z) as f:gt=gt_rows(f.read('gt/traj_lidar_outdoor_hard_01.txt'))
        assert sha(paths[0])==a['source_files'][0]['db3_sha256'] and len(gt)==a['reference_count']
        gt=(np.array([x[0] for x in gt],dtype=np.int64),np.array([x[1] for x in gt]))
        assert np.all(np.diff(gt[0])>0)
        with sqlite3.connect(paths[0].resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as src,sqlite3.connect(runtime/'tape.sqlite') as dst:
            src.execute('PRAGMA trusted_schema=OFF')
            ids={nm:(i,typ) for i,nm,typ in src.execute('SELECT id,name,type FROM topics') if nm in a['runtime_input_topics']}
            assert set(ids)==set(a['runtime_input_topics'])
            _,b=src.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id LIMIT 1',(ids['/livox/lidar'][0],)).fetchone()
            start,_=head(b);stop=start+60_000_000_000
            dst.execute('CREATE TABLE packets(seq INTEGER PRIMARY KEY,topic TEXT NOT NULL,stamp_ns INTEGER NOT NULL,bag_ns INTEGER NOT NULL,data BLOB NOT NULL)')
            ix={i:nm for nm,(i,typ) in ids.items()}
            counts={nm:0 for nm in ids}; scans=[];lid='/livox/lidar' if ds=='D03' else '/livox/points'
            seq=0;prev={}
            for i,arrival,b in src.execute('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ('+','.join('?' for _ in ix)+') AND timestamp BETWEEN ? AND ? ORDER BY timestamp,id',(*ix,start-2_000_000_000,stop+3_000_000_000)):
                stamp,_=head(b)
                if not start<=stamp<stop:continue
                nm=ix[i];assert stamp>prev.get(nm,-1);prev[nm]=stamp
                dst.execute('INSERT INTO packets VALUES(?,?,?,?,?)',(seq,nm,stamp,arrival,b));seq+=1;counts[nm]+=1
                if nm==lid:scans.append((stamp,arrival))
            assert counts==a['clip']['stream_counts'],(counts,a['clip']['stream_counts'])
            dst.commit()
        records=[];seed=None
        for ts,arrival in scans:
            rr=assoc(gt,ts,ds)
            if rr is not None:
                p,gap=rr;records.append([ts,*p,gap])
                if seed is None and ts>=start+4_000_000_000:
                    assert ts<=start+5_000_000_000,'no qualified reference near fixed 4s known-seed epoch'
                    seed=dict(dataset=ds,stamp_ns=ts,bag_ns=arrival,pose_xyzw=p,frame='map',base_frame='livox_frame',source='one reference-derived known seed at first qualified cloud after 4s',reference_gap_ns=gap,promotion=False)
        assert seed and len(records)>0
        with (ev/'reference.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','x','y','z','qx','qy','qz','qw','reference_gap_ns']);w.writerows(records)
        with (ev/'clouds.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','bag_ns']);w.writerows(scans)
        (runtime/'seed.json').write_text(json.dumps(seed,indent=2)+'\n')
        meta=dict(stage='E06-B1-prepare',dataset=ds,source_run=52203040083,source_db_sha256=sha(paths[0]),map_sha256=sha(runtime/'map.pcd'),tape_sha256=sha(runtime/'tape.sqlite'),seed_sha256=sha(runtime/'seed.json'),clip_start_ns=start,clip_stop_ns=stop,counts=counts,topics=a['runtime_input_topics'],s1_cloud_topic=lid,reference_rows=len(records),reference_sha256=sha(ev/'reference.csv'),clouds_sha256=sha(ev/'clouds.csv'),reference_pose_frame_hypothesis='T_map_lidar, no alignment',diagnostic_only=True,formal_accuracy=False,promotion=False)
        for dest in (runtime,ev):(dest/'manifest.json').write_text(json.dumps(meta,indent=2)+'\n')
        print(ds,counts,'reference coverage',len(records),'seed offset s',(seed['stamp_ns']-start)/1e9)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
