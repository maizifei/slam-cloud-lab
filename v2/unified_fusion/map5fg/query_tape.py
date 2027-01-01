"""Extract sparse, raw sensor-frame scan evidence from locked native sources.
No map, reference trajectory, localization result or pose used. No deskew.
"""
import hashlib,json,math,os,shutil,sqlite3,subprocess,sys,tempfile
from pathlib import Path
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores,get_typestore
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map5d'))
import mag_inventory as inv
DT={1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}
PERIOD=5_000_000_000
def write(p,d):p.write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
def hashfile(p,kind='sha256'):
    with p.open('rb') as f:return hashlib.file_digest(f,kind).hexdigest()
def run(args,timeout):
    p=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
    if p.returncode:raise RuntimeError(Path(args[0]).name+' exit='+str(p.returncode))
    return p.stdout
def xyz(msg):
    fields={f.name:f for f in msg.fields};names=list('xyz')
    assert all(n in fields and fields[n].count==1 and fields[n].datatype in DT for n in names)
    endian='>' if msg.is_bigendian else '<'
    dt=np.dtype(dict(names=names,formats=[endian+DT[fields[n].datatype] for n in names],offsets=[fields[n].offset for n in names],itemsize=msg.point_step))
    assert msg.height>0 and msg.width>0 and msg.row_step>=msg.point_step*msg.width
    data=bytes(msg.data);assert len(data)==msg.row_step*msg.height
    z=np.ndarray((msg.height,msg.width),dtype=dt,buffer=data,strides=(msg.row_step,msg.point_step))
    v=np.column_stack([z[n].reshape(-1) for n in names]).astype(np.float64)
    v=v[np.isfinite(v).all(axis=1)]
    assert len(v)>0
    return v,data
def save(path,v):
    # Preserve every finite point and precision; no fit/downsampling.
    f4=v.astype('<f4')
    err=float(np.max(np.abs(v-f4.astype(np.float64))))
    assert np.isfinite(f4).all()
    vv=f4 if err<=.0001 else v.astype('<f8');n=len(vv);s=vv.dtype.itemsize
    with path.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE {s} {s} {s}\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode());vv.tofile(f)
    return dict(file=path.name,pcd_sha256=hashfile(path),bytes=path.stat().st_size,scalar_bytes=s,float32_max_candidate_error=err,finite_points=n,xyz_min=v.min(axis=0).tolist(),xyz_max=v.max(axis=0).tolist())
def sample_stream(p,lock,out,q):
    scans=out/'scans';scans.mkdir()
    rows=[];total=0;first=None;last=None;prev_bin=-1
    store=get_typestore(Stores.ROS1_NOETIC if lock['format']=='rosbag1' else Stores.ROS2_HUMBLE)
    def take(t,raw,typ):
        nonlocal total,first,last,prev_bin
        t=int(t);total+=1
        if first is None:first=t
        assert last is None or t>=last,'record order not monotonic'
        last=t;b=(t-first)//PERIOD
        if b<=prev_bin:return
        prev_bin=b
        m=store.deserialize_ros1(raw,typ) if lock['format']=='rosbag1' else store.deserialize_cdr(raw,typ)
        v,data=xyz(m);stamp=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
        item=save(scans/(f'{len(rows):04d}-{t}.pcd'),v)
        item.update(record_ns=t,header_ns=stamp,record_minus_header_ns=t-stamp,source_bin=int(b),frame_id=m.header.frame_id,
          raw_message_sha256=hashlib.sha256(raw).hexdigest(),raw_data_sha256=hashlib.sha256(data).hexdigest(),
          original_points=int(m.width)*int(m.height),point_step=int(m.point_step),row_step=int(m.row_step),big_endian=bool(m.is_bigendian),
          original_fields=[dict(name=f.name,offset=int(f.offset),datatype=int(f.datatype),count=int(f.count)) for f in m.fields])
        rows.append(item)
        if len(rows)%20==0:print('scans extracted:',len(rows),flush=True)
    if lock['format']=='rosbag1':
        with Reader(p) as bag:
            cs=[c for c in bag.connections if c.topic==lock['topic']]
            assert cs and all(c.msgtype=='sensor_msgs/msg/PointCloud2' for c in cs)
            for c,t,raw in bag.messages(connections=cs):take(t,raw,c.msgtype)
    else:
        # Immutable, read-only raw SQLite acquisition. Select only lidar; no pose/truth topics.
        with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
            topics=db.execute('SELECT id,type,serialization_format FROM topics WHERE name=?',(lock['topic'],)).fetchall()
            assert len(topics)==1 and topics[0][1:] == ('sensor_msgs/msg/PointCloud2','cdr')
            tid,typ,_=topics[0]
            # Enumerate timestamps first; fetch BLOB only for selected scans.
            for mid,t in db.execute('SELECT id,timestamp FROM messages WHERE topic_id=? ORDER BY timestamp,id',(tid,)):
                if first is None or (t-first)//PERIOD>prev_bin:
                    raw=db.execute('SELECT data FROM messages WHERE id=?',(mid,)).fetchone()[0]
                else:raw=None
                take(t,raw,typ)
    assert total==lock['expected_count'],(total,lock['expected_count'])
    assert len(rows)>20 and len({r['frame_id'] for r in rows})==1 and rows[0]['frame_id']
    write(out/'query-roster.json',rows)
    ds=np.diff([r['header_ns'] for r in rows]);dr=np.diff([r['record_ns'] for r in rows])
    q.update(topic_count=total,record_start_ns=first,record_end_ns=last,scans=len(rows),frame_id=rows[0]['frame_id'],
       record_schedule='first source scan in each occupied 5 second record-time bin from first scan',
       max_record_interval_s=float(max(dr)/1e9),header_monotonic=bool(np.all(ds>0)),max_header_interval_s=float(max(ds)/1e9),
       total_finite_points=sum(r['finite_points'] for r in rows),roster_sha256=hashfile(out/'query-roster.json'),
       point_time_fields_preserved_as_schema_only=True,header_semantics_unqualified=True,raw_scan_tape=True)
def main(case,out):
    lock=json.loads((H/'QUERY_LOCK.json').read_text())[case];src=lock['source']
    out.mkdir(parents=True,exist_ok=True)
    q=dict(case=case,source_lock=lock,stage='access',source_verified=False,native_raw_scan_tape=False,
           trajectory_truth_read=False,prior_map_read=False,pose_seed_provided=False,deskewed=False,formal_accuracy=False,promotion=False)
    try:
        with tempfile.TemporaryDirectory(prefix='query-',dir='/tmp') as t:
            tmp=Path(t);cfg=tmp/'rclone.conf';cfg.touch(mode=0o600);cfg.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
            def drive(args,timeout):return run(['rclone','--config',str(cfg),'--log-level','ERROR','--stats','0','--timeout','90s','--retries','1',*args],timeout)
            remote=lock['root']+src['path']
            m=inv.observed(json.loads(drive(['lsjson','--stat','--hash',remote],120)))
            assert m['size']==src['bytes'] and m['md5']==src['md5'] and m['id']==src['id'] and m['is_dir'] is False
            extra=lock.get('bag',{}).get('bytes',0)
            assert shutil.disk_usage(tmp).free>src['bytes']+extra+4*1024**3,'insufficient disk for exact acquisition'
            dst=tmp/Path(src['path']).name;q['stage']='source_download';write(out/'report.json',q)
            drive(['copyto',remote,str(dst)],3600)
            assert dst.stat().st_size==src['bytes'] and hashfile(dst,'md5')==src['md5'] and hashfile(dst)==src['sha256']
            q['source_verified']=True;q['stage']='source_verified';write(out/'report.json',q)
            if lock['format']=='rosbag1':
                b=lock['bag']; assert Path(b['path']).name==b['path']
                assert shutil.disk_usage(tmp).free>b['bytes']+3*1024**3
                run(['7z','x','-y','-spd','-o'+str(tmp),str(dst),b['path']],1800)
                bag=tmp/b['path'];assert bag.is_file() and not bag.is_symlink() and bag.stat().st_size==b['bytes'] and hashfile(bag)==b['sha256']
                dst.unlink();dst=bag
                q['bag_verified']=True
            q['stage']='scan_extraction';write(out/'report.json',q)
            sample_stream(dst,lock,out,q)
            q.update(stage='completed',native_raw_scan_tape=True)
    finally:
        write(out/'report.json',q);print(json.dumps(q),flush=True)
if __name__=='__main__':main(sys.argv[1],Path(sys.argv[2]))
