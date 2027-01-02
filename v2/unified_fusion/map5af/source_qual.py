"""Acquire exact registered alternate native data sources. No reference trajectory,
map fitting, or truth-derived GNSS. Inspect actual sensor messages and timings."""
import collections,hashlib,json,math,os,shutil,sqlite3,struct,subprocess,sys,tempfile
from pathlib import Path
import numpy as np
import yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'));import receipt as R
sys.path.insert(0,str(U/'map5d'));import mag_inventory as inv
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores,get_typestore
FIX='sensor_msgs/msg/NavSatFix';IMU='sensor_msgs/msg/Imu';CLOUD='sensor_msgs/msg/PointCloud2'
FP='gdrive:FusionPortableV2_dataset_release/';MAG='gdrive:IROS26_Mag4D/'
def lock_inv(dataset,root):
    name='map5BR1-FPV2-source-inventory' if dataset=='FPV2' else 'map5BR2-MAG4D-source-inventory'
    file=U/('map5d' if dataset=='FPV2' else 'map5d_r1')/'ARTIFACT_LOCK.json'
    q=R.read(file)[name];R.meta(q);R.tree(q,root)
    rows=R.read(root/'source-inventory.json');return rows
def unique(rows,path):
    z=[r for r in rows if r['path']==path];assert len(z)==1,(path,len(z));z=z[0]
    assert z['id'] and z['bytes']>0 and z['md5'];return z
class Drive:
    def __init__(self,tmp,root):
        self.root=root;self.cfg=tmp/'rclone.conf';self.cfg.touch(mode=0o600);self.cfg.write_text(inv.config(os.environ.pop('DRIVE_CONFIG')))
    def run(self,args,timeout=120):
        r=subprocess.run(['rclone','--config',str(self.cfg),'--log-level','ERROR','--stats','0','--timeout','90s','--retries','1',*args],stdout=subprocess.PIPE,stderr=subprocess.PIPE,timeout=timeout)
        if r.returncode:raise RuntimeError('rclone operation failed, exit='+str(r.returncode))
        return r.stdout
    def fetch(self,row,dst,timeout=3600):
        remote=self.root+row['path'];z=inv.observed(json.loads(self.run(['lsjson','--stat','--hash',remote])))
        assert (z['id'],z['size'],z['md5'],z['is_dir'])==(row['id'],row['bytes'],row['md5'],False)
        self.run(['copyto',remote,str(dst)],timeout)
        assert dst.stat().st_size==row['bytes'] and inv.digest(dst,'md5')==row['md5']
        return dict(source=row,sha256=R.sha(dst),bytes=dst.stat().st_size)
def epoch(raw,ros1=True):
    # ROS1 Header: seq, sec, nsec. ROS2 CDR: encapsulation, sec, nsec.
    if not ros1:assert raw[:4]==b'\0\1\0\0'
    s,n=struct.unpack_from('<II' if ros1 else '<iI',raw,4)
    assert n<10**9;return int(s)*10**9+int(n)
def frame(m):return str(m.header.frame_id)
def finite(v):return float(v) if np.isfinite(v) else None
def fixrow(m,r,raw,ros1):
    t=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec);assert t==epoch(raw,ros1)
    cov=np.array(m.position_covariance).reshape(3,3);lla=np.array([m.latitude,m.longitude,m.altitude]);status=int(m.status.status);ctype=int(m.position_covariance_type)
    positive=bool(np.isfinite(cov).all() and np.all(np.diag(cov)>0) and np.min(np.linalg.eigvalsh((cov+cov.T)*.5))>0)
    valid=bool(status>=0 and ctype>0 and positive and np.isfinite(lla).all() and abs(lla[0])<=90 and abs(lla[1])<=180 and (abs(lla[0])+abs(lla[1]))>1e-6)
    return dict(record_ns=int(r),header_ns=t,frame_id=frame(m),status=status,service=int(m.status.service),covariance_type=ctype,latitude=finite(lla[0]),longitude=finite(lla[1]),altitude=finite(lla[2]),covariance=[finite(v) for v in cov.ravel()],valid_covariance_and_status=valid,horizontal_sigma_m=float(np.sqrt(max(cov[0,0],cov[1,1]))) if positive else None,vertical_sigma_m=float(np.sqrt(cov[2,2])) if positive else None,raw_sha256=hashlib.sha256(raw).hexdigest())
def intervals(ts,gap=2500000000):
    ts=sorted(set(ts))
    if not ts:return []
    result=[];lo=prev=ts[0];n=1
    for t in ts[1:]:
        if t-prev>gap:result.append([lo,prev,n]);lo=t;n=0
        n+=1;prev=t
    result.append([lo,prev,n]);return result
def stats(ts):
    a=np.array(ts,dtype=np.int64);d=np.diff(a);pos=d[d>0]
    return dict(count=len(ts),first_ns=int(a[0]) if len(a) else None,last_ns=int(a[-1]) if len(a) else None,nonmonotonic_or_duplicate=int(np.sum(d<=0)),median_positive_period_s=float(np.median(pos)/1e9) if len(pos) else None,max_gap_s=float(np.max(pos)/1e9) if len(pos) else None)
def summary(fixes,clocks):
    valid=[r for r in fixes if r['valid_covariance_and_status']]
    s=dict(all_count=len(fixes),status_counts=dict(collections.Counter(r['status'] for r in fixes)),covariance_type_counts=dict(collections.Counter(r['covariance_type'] for r in fixes)),valid_count=len(valid),frame_ids=sorted({r['frame_id'] for r in fixes}),raw_header=stats([r['header_ns'] for r in fixes]),valid_header=stats([r['header_ns'] for r in valid]),valid_reported_horizontal_sigma_percentiles_m=np.percentile([r['horizontal_sigma_m'] for r in valid],[0,50,95,100]).tolist() if valid else None)
    if not clocks:return s
    lo=max(z[0] for z in clocks);hi=min(z[-1] for z in clocks)
    for cap in (1.,5.,10.):
        selected=[r['header_ns'] for r in valid if r['horizontal_sigma_m']<=cap and lo<=r['header_ns']<=hi]
        runs=intervals(selected);length=max((z[1]-z[0] for z in runs),default=0)/1e9
        s['sigma_le_'+str(int(cap))+'m']=dict(count=len(selected),longest_contiguous_s=length,runs=[dict(first_ns=a,last_ns=b,count=n) for a,b,n in runs],candidate_60s=length>=60)
    s['all_valid_in_sensor_common_span_count']=sum(lo<=r['header_ns']<=hi for r in valid)
    return s
def save_raw(out,records):
    # Small GNSS-only lossless source tape, no original payload modification.
    db=sqlite3.connect(out/'native-gnss.sqlite3');db.execute('CREATE TABLE gnss(id INTEGER PRIMARY KEY, topic TEXT, record_ns INTEGER, header_ns INTEGER, raw BLOB)')
    db.executemany('INSERT INTO gnss(topic,record_ns,header_ns,raw) VALUES(?,?,?,?)',records);db.commit();db.close()
def inspect_fp(bag,out,report):
    store=get_typestore(Stores.ROS1_NOETIC);sensor_times={};fixes=collections.defaultdict(list);records=[]
    with Reader(bag) as b:
        report['topics']=[dict(topic=c.topic,type=c.msgtype,count=c.msgcount) for c in b.connections]
        fs=[c for c in b.connections if c.msgtype==FIX];ss=[c for c in b.connections if c.msgtype in (IMU,CLOUD) and (c.topic.startswith('/os_cloud_node/') or c.msgtype==IMU)]
        assert any(c.msgtype==CLOUD for c in ss) and any(c.msgtype==IMU for c in ss)
        for c,r,raw in b.messages(connections=fs+ss):
            if c.msgtype==FIX:
                m=store.deserialize_ros1(raw,c.msgtype);row=fixrow(m,r,raw,True);fixes[c.topic].append(row);records.append((c.topic,int(r),row['header_ns'],bytes(raw)))
            else:
                sensor_times.setdefault(c.topic,[]).append(epoch(raw,True))
    report['sensor_header_statistics']={k:stats(v) for k,v in sensor_times.items()}
    # Match the known native Ouster IMU/cloud pair where present, otherwise
    # keep the hardware identity unresolved rather than claim a clock match.
    lidar='/os_cloud_node/points';imu=next((k for k in ('/os_cloud_node/imu/data_raw','/os_cloud_node/imu') if k in sensor_times),None)
    clocks=[sensor_times[lidar],sensor_times[imu]] if lidar in sensor_times and imu else []
    report['native_pair']={'lidar':lidar if lidar in sensor_times else None,'imu':imu,'pair_hardware_candidate':bool(clocks)}
    report['gnss_summary']={k:summary(v,clocks) for k,v in fixes.items()}
    R.write(out/'gnss-rows.json',dict(fixes));save_raw(out,records)
    R.write(out/'sensor-header-roster.json',sensor_times)
def inspect_mag(bag,out,report):
    store=get_typestore(Stores.ROS2_HUMBLE);fixes=collections.defaultdict(list);records=[];sensor_times={}
    with sqlite3.connect(bag.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as b:
        topics=list(b.execute('SELECT id,name,type,serialization_format FROM topics'))
        report['topics']=[dict(topic=n,type=t,serialization_format=f,count=b.execute('SELECT COUNT(*) FROM messages WHERE topic_id=?',(i,)).fetchone()[0]) for i,n,t,f in topics]
        for i,n,t,f in topics:
            if t==FIX:
                assert f=='cdr'
                for r,raw in b.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id',(i,)):
                    m=store.deserialize_cdr(raw,t);row=fixrow(m,r,raw,False);fixes[n].append(row);records.append((n,int(r),row['header_ns'],bytes(raw)))
            elif n in ('/livox/imu','/livox/lidar'):
                assert f=='cdr' and t in (IMU,CLOUD)
                sensor_times[n]=[epoch(z,False) for (z,) in b.execute('SELECT substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY timestamp,id',(i,))]
    report['sensor_header_statistics']={k:stats(v) for k,v in sensor_times.items()}
    clocks=[sensor_times[k] for k in ('/livox/lidar','/livox/imu') if k in sensor_times]
    report['native_pair']={'lidar':'/livox/lidar' if '/livox/lidar' in sensor_times else None,'imu':'/livox/imu' if '/livox/imu' in sensor_times else None,'pair_hardware_candidate':len(clocks)==2}
    report['gnss_summary']={k:summary(v,clocks if len(clocks)==2 else []) for k,v in fixes.items()}
    R.write(out/'gnss-rows.json',dict(fixes));save_raw(out,records);R.write(out/'sensor-header-roster.json',sensor_times)
def safe_member(x):
    return bool(x and not Path(x).is_absolute() and all(k not in ('..','.','') and not k.startswith('-') for k in x.split('/')) and '\\' not in x and ':' not in x and x.lower().endswith('.bag'))
def source(dataset,seq,inventory,out):
    out.mkdir(parents=True,exist_ok=True)
    q=dict(stage='source_lookup',dataset=dataset,sequence=seq,formal_accuracy=False,formal_admission=False,promotion=False,reference_or_map_read=False,actual_GNSS_inspected=False)
    try:
      rows=lock_inv(dataset,inventory)
      with tempfile.TemporaryDirectory(prefix='map5ac-',dir='/tmp') as td:
        tmp=Path(td);d=Drive(tmp,FP if dataset=='FPV2' else MAG)
        if dataset=='FPV2':
            row=unique(rows,'sensor_data/'+seq+'.7z');q['source']=row
            assert row['bytes']<=12_000_000_000
            q['stage']='source_download';R.write(out/'report.json',q)
            if shutil.disk_usage(tmp).free<row['bytes']+4*1024**3:q['stage']='blocked_disk_before_download';return
            ar=tmp/'source.7z';q['archive_receipt']=d.fetch(row,ar);q['stage']='verified_archive';R.write(out/'report.json',q)
            p=subprocess.run(['7z','l','-slt','-ba',str(ar)],capture_output=True,timeout=120);assert p.returncode==0
            entries=[dict(line.split(' = ',1) for line in block.splitlines() if ' = ' in line) for block in p.stdout.decode().strip().split('\n\n')]
            files=[z for z in entries if z.get('Path') and z.get('Folder','-')!='+'];q['archive_members']=[dict(path=z.get('Path'),size=z.get('Size')) for z in files];q['stage']='archive_member_selection';R.write(out/'report.json',q)
            bags=[z for z in files if safe_member(z['Path'])];assert len(bags)==1, 'expected exactly one safe native bag';files=bags
            name=files[0]['Path'];size=int(files[0]['Size']);q['bag_listed']={'path':name,'size':size}
            if shutil.disk_usage(tmp).free<size+3*1024**3:q['stage']='blocked_disk_before_extract';return
            p=subprocess.run(['7z','x','-y','-spd','-o'+str(tmp),str(ar),name],capture_output=True,timeout=2400);assert p.returncode==0
            bag=tmp/name;assert bag.is_file() and not bag.is_symlink() and bag.resolve().is_relative_to(tmp) and bag.stat().st_size==size
            ar.unlink();q['bag_receipt']={'path':name,'size':size,'sha256':R.sha(bag)};q['stage']='actual_source_inspection';R.write(out/'report.json',q)
            inspect_fp(bag,out,q)
        else:
            row=unique(rows,'bags/'+seq+'/'+seq+'_0.db3');meta=unique(rows,'bags/'+seq+'/metadata.yaml');q['source']=row
            assert row['bytes']<=18_000_000_000
            q['metadata_receipt']=d.fetch(meta,out/'metadata.yaml',120);q['stage']='source_download';R.write(out/'report.json',q)
            if shutil.disk_usage(tmp).free<row['bytes']+3*1024**3:q['stage']='blocked_disk_before_download';return
            bag=tmp/'source.db3';q['bag_receipt']=d.fetch(row,bag);q['stage']='actual_source_inspection';R.write(out/'report.json',q)
            inspect_mag(bag,out,q)
        q['actual_GNSS_inspected']=True;q['stage']='completed'
        q['candidate_60s_sigma1']=any(v.get('sigma_le_1m',{}).get('candidate_60s',False) for v in q['gnss_summary'].values())
        q['candidate_60s_sigma5']=any(v.get('sigma_le_5m',{}).get('candidate_60s',False) for v in q['gnss_summary'].values())
        q['candidate_60s_sigma10']=any(v.get('sigma_le_10m',{}).get('candidate_60s',False) for v in q['gnss_summary'].values())
        q['sensor_overlap_is_not_map_overlap']=True;q['rtk_verified']=False
    finally:R.write(out/'report.json',q);print(json.dumps({k:v for k,v in q.items() if k not in ('gnss_summary','source_evidence')},allow_nan=False),flush=True)
def metadata(inventory,out):
    out.mkdir(parents=True,exist_ok=True);rows=lock_inv('FPV2',inventory)
    q=dict(stage='metadata_lookup',formal_admission=False,promotion=False,source_evidence=[])
    try:
      with tempfile.TemporaryDirectory() as td:
        d=Drive(Path(td),FP)
        paths=['calibration_files/dataset_cfg/dataset_info.yaml','calibration_files/dataset_cfg/dataset_sensor_calibration.yaml']
        paths += sorted(r['path'] for r in rows if (r['path'].startswith('calibration_files/dataset_cfg/mini_hercules/') or r['path'].split('/')[-1] in ('ouster00_imu.yaml','body_imu.yaml','mini_hercules_wheel.yaml')) and r['path'].endswith('.yaml') and r['bytes']<=32768)
        assert len(paths)<=100
        for i,path in enumerate(paths):
            row=unique(rows,path);dst=out/'metadata'/path;dst.parent.mkdir(parents=True,exist_ok=True)
            rec=d.fetch(row,dst,120);source=dst.read_text(errors='replace')
            rec['relevant_lines']=[dict(line=j+1,text=line.strip()) for j,line in enumerate(source.splitlines()) if any(k in line.lower() for k in ('gnss','gps','rtk','antenna','timesync','time_offset','timeoffset','time_sync','time_delay','timestamp'))]
            q['source_evidence'].append(rec)
        q['stage']='completed';q['explicit_antenna_or_clock_evidence_candidates']=sum(bool(r['relevant_lines']) for r in q['source_evidence']);q['not_calibration_certificate']=True
    finally:R.write(out/'report.json',q);print(json.dumps({k:v for k,v in q.items() if k not in ('gnss_summary','source_evidence')},allow_nan=False),flush=True)
if __name__=='__main__':
    mode,*z=sys.argv[1:]
    if mode=='metadata':metadata(*map(Path,z))
    else:source(z[0],z[1],*map(Path,z[2:]))
