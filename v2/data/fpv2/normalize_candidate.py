"""C3-A: ROS1 to ROS2 candidate, preserving data and clocks, not fusion qualification."""
import argparse,array,collections,hashlib,json,os,shutil,sqlite3,struct,subprocess,sys,tempfile
from pathlib import Path
from inspect_semantics import bag_connections,chunks,record,decode,schemas,calib_summary
from inspect_source import members,readn,u32,time_ns
from probe import run
HERE=Path(__file__).resolve().parent
DATA=HERE.parent
sys.path[:0]=[str(DATA),str(DATA/'plugins'),str(DATA.parent/'runner')]
import gdrive,bundle,native
from common import require,write,read,digest,canonical
REQUEST=HERE/'c3a-request.json'
C2=HERE/'c2b-request.json'
OUT=Path('evidence/fpv2-c3a')
ROLES={'lidar':'/os_cloud_node/points','imu':'/os_cloud_node/imu/data_raw','imu_stim300':'/stim300/imu/data_raw','imu_3dm':'/3dm_ins/imu/data_raw'}
PROFILE='fpv2-ros1-lio-candidate-v1'
def resolve(r):
    c=read(C2)
    require(r['experiment_id']=='V2-P1-06-C3-A' and r['source_run']==50715715882 and r['source_artifact']==17401978354 and r['roles']==ROLES and r['bag']==c['bag'],'candidate provenance')
    require(r['topics']==[x for x in c['topics'] if x['topic'] in ROLES.values()] and len(r['files'])==9 and all(all(a[k]==v for k,v in b.items()) for a,b in zip(r['files'],c['files'])),'C2-B locks changed')
    require(r['source']=={k:c['source'][k] for k in ('provider','remote','dataset_directory')} and r['reference_scope']=='conditional_INS_6dof_unregistered_frame_not_independent_GNSS_truth' and r['executable_catalog'] is False and r['promotion'] is False,'qualification boundary')
    # A selective dependency fingerprint, isolated from legacy all-top-level-file contract keys.
    dependencies=[HERE/'normalize_candidate.py',HERE/'inspect_source.py',HERE/'inspect_semantics.py',HERE/'probe.py',DATA/'plugins/gdrive.py',DATA/'bundle.py',DATA/'common.py',REQUEST,C2]
    provenance={str(p.relative_to(DATA)):digest(p) for p in dependencies}
    spec=dict(dataset='fpv2',sequence='ugv_parking02',provider=r['source']['provider'],normalizer=PROFILE,snapshot=PROFILE,topics=r['roles'],sequence_lock={'counts':{x['topic']:x['count'] for x in r['topics']}},reference_scope=r['reference_scope'],dependencies=provenance,source_locks=r['files'],raw_bag=r['bag'])
    spec['contract_key']=canonical(spec)
    return spec
def length(h,b):
    h.update(struct.pack('<Q',len(b)));h.update(b)
def header(v):
    return (v['header']['stamp'],v['header']['frame_id'])
CLOUD=('height','width','is_bigendian','point_step','row_step','is_dense')
VECTORS={'orientation':('x','y','z','w'),'angular_velocity':('x','y','z'),'linear_acceleration':('x','y','z')}
def fingerprint(h,stamp,typ,v):
    h.update(struct.pack('<q',stamp));ns,frame=header(v)
    h.update(struct.pack('<q',ns));length(h,frame.encode())
    if typ=='sensor_msgs/PointCloud2':
        length(h,json.dumps([*[v[k] for k in CLOUD],v['fields']],sort_keys=True,separators=(',',':')).encode())
        length(h,v['data'])
    else:
        require(typ=='sensor_msgs/Imu','unexpected candidate type')
        for k,keys in VECTORS.items():
            h.update(struct.pack('<'+'d'*len(keys),*[v[k][a] for a in keys]))
            h.update(struct.pack('<9d',*v[k+'_covariance']))
def from_ros2(m,typ):
    v={'header':{'stamp':m.header.stamp.sec*10**9+m.header.stamp.nanosec,'frame_id':m.header.frame_id}}
    if typ=='sensor_msgs/PointCloud2':
        v.update({k:getattr(m,k) for k in CLOUD});v['fields']=[{k:getattr(f,k) for k in ('name','offset','datatype','count')} for f in m.fields];v['data']=memoryview(m.data)
    else:
        for k,axes in VECTORS.items():
            v[k]={a:getattr(getattr(m,k),a) for a in axes};v[k+'_covariance']=list(getattr(m,k+'_covariance'))
    return v
def to_ros2(v,typ):
    from sensor_msgs.msg import PointCloud2,PointField,Imu
    m=PointCloud2() if typ=='sensor_msgs/PointCloud2' else Imu()
    ns,frame=header(v);m.header.stamp.sec,m.header.stamp.nanosec=divmod(ns,10**9);m.header.frame_id=frame
    if typ=='sensor_msgs/PointCloud2':
        for k in CLOUD:setattr(m,k,v[k])
        require(v['height']==128 and v['width']==1024 and v['point_step']==48 and v['row_step']==49152 and not v['is_bigendian'] and len(v['data'])==v['row_step']*v['height'],'unexpected organized cloud')
        m.fields=[PointField(**f) for f in v['fields']]
        m.data=array.array('B',v['data'])
    else:
        for k,axes in VECTORS.items():
            for a in axes:setattr(getattr(m,k),a,v[k][a])
            setattr(m,k+'_covariance',v[k+'_covariance'])
    return m
def convert(bag,root,r):
    import rosbag2_py
    from rclpy.serialization import serialize_message,deserialize_message
    from sensor_msgs.msg import PointCloud2,Imu
    locks={x['topic']:x for x in r['topics']}
    connections=bag_connections(bag);selected={}
    for cid,(name,typ,md5,definition) in connections.items():
        if name in locks:
            require(typ==locks[name]['type'] and md5==locks[name]['md5'],'ROS1 MD5/schema mismatch')
            selected[cid]=(name,typ,schemas(typ,definition)[0])
    require(set(x[0] for x in selected.values())==set(locks),'missing selected connections')
    writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(root),storage_id='sqlite3'),rosbag2_py.ConverterOptions('cdr','cdr'))
    for i,(name,lock) in enumerate(locks.items(),1):
        writer.create_topic(rosbag2_py.TopicMetadata(id=i,name=name,type=lock['type'].replace('/','/msg/'),serialization_format='cdr'))
    hashes={k:hashlib.sha256() for k in locks};count=collections.Counter()
    for chunk,size,_ in chunks(bag):
        while (rec:=record(chunk,size)) is not None:
            h,n=rec
            if h[b'op']!=b'\x02' or u32(h[b'conn']) not in selected:chunk.seek(n,1);continue
            name,typ,defs=selected[u32(h[b'conn'])]
            stamp=time_ns(h[b'time'])
            v=decode(typ,defs,readn(chunk,n))
            fingerprint(hashes[name],stamp,typ,v)
            m=to_ros2(v,typ);b=serialize_message(m)
            writer.write(name,b,stamp);count[name]+=1
    del writer
    expected={x['topic']:x['count'] for x in r['topics']}
    require(dict(count)==expected,'ROS1 selected counts changed')
    # Independently deserialize the persisted ROS2 DB, not just in-memory objects.
    dbs=list(root.glob('*.db3'));require(len(dbs)==1,'single finalized sqlite bag required')
    recovered={k:hashlib.sha256() for k in locks};actual=collections.Counter()
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro',uri=True) as con:
        for name,stamp,b in con.execute('select t.name,m.timestamp,m.data from messages m join topics t on m.topic_id=t.id order by m.id'):
            typ=locks[name]['type']
            m=deserialize_message(b,PointCloud2 if typ=='sensor_msgs/PointCloud2' else Imu)
            fingerprint(recovered[name],stamp,typ,from_ros2(m,typ));actual[name]+=1
    source={k:v.hexdigest() for k,v in hashes.items()};target={k:v.hexdigest() for k,v in recovered.items()}
    require(dict(actual)==expected and source==target,'ROS2 semantic readback differs')
    return dict(counts=expected,source_ordered_sha256=source,readback_ordered_sha256=target,semantic_readback_equal=True,hash_version='stamp-header-frame-fields-payload-v1',ros1_header_seq='not represented in ROS2 Header',timestamp_policy='original bag record and message header preserved; point t not transformed',gnss_included=False,reference_included=False)
def execute(r,spec,out,work,secret):
    result=dict(experiment_id=r['experiment_id'],normalization_pass=False,promotion=False,executable_catalog=False,algorithm_run=False,reference_scope=r['reference_scope'])
    out.mkdir(parents=True,exist_ok=True)
    try:
        work.mkdir();work=work.resolve();out=out.resolve()
        os.chdir(work)
        def report(files):
            receipt=dict(provider=spec['provider'],source_run=r['source_run'],source_artifact=r['source_artifact'],files=files)
            write(Path('source-receipt.json'),receipt);write(out/'source-receipt.json',receipt)
        with tempfile.TemporaryDirectory(prefix='private-',dir=work) as d:
            tmp=Path(d)
            paths=gdrive.acquire(r['source'],r['files'],tmp/'download',secret,report);del secret
            lock=r['bag'];archive=paths[r['files'][1]['path']]
            require(members(run(['7z','l','-slt','-ba',str(archive)],300).decode())==[dict(path=lock['path'],bytes=lock['bytes'],directory=False)],'archive member mismatch')
            require(shutil.disk_usage(tmp).free>lock['bytes']+1024**3,'unpack disk budget')
            dst=tmp/'extracted';dst.mkdir()
            run(['7z','x','-y','-spd','-o'+str(dst),str(archive),lock['path']],1200)
            bag=dst/lock['path']
            require(bag.is_file() and not bag.is_symlink() and bag.stat().st_size==lock['bytes'] and digest(bag)==lock['sha256'],'raw ROS1 bag lock mismatch')
            archive.unlink()
            require(shutil.disk_usage(tmp).free>6*1024**3,'normalization disk budget')
            def normalizer(s,root):
                receipt=convert(bag,root/'sensors',r)
                write(out/'conversion.json',receipt)
                (root/'reference').mkdir()
                shutil.copyfile(paths[r['files'][0]['path']],root/'reference'/'conditional_ins.tum')
                cal={Path(l['path']).name:calib_summary(paths[l['path']]) for l in r['files'][5:]}
                require(all('parse_status' not in x for x in cal.values()),'calibration YAML parse failed')
                calibration=dict(status='candidate raw calibration only; algorithm transform direction/time semantics not yet qualified',release='20230426_calib',official_sensor_calibration=cal,ouster_static_tf=dict(parent='ouster00',child='ouster00_imu',translation_m=[.006253,-.011775,.007645],quaternion_xyzw=[0,0,0,1],source='C2-B locked raw TF audit'))
                obs=dict(lidar='sensor_msgs/msg/PointCloud2',point_time='original uint32 t retained; header origin unqualified',semantics='preserve raw; no algorithm configuration',gnss_available=False)
                return receipt,calibration,obs,receipt['counts']
            bundle.NORMALIZERS[PROFILE]=normalizer
            m=bundle.normalize(spec,Path('bundle'));write(out/'bundle-manifest.json',m)
            shutil.copyfile('bundle/calibration.json',out/'calibration.json')
        native.publish(spec,Path('bundle'),Path('store'))
        public=native.restore(spec,Path('store'),Path('view'))
        require(native.check_input(Path('view'))==public,'consumer view check failed')
        write(out/'input-manifest.json',public)
        user='fpv2-check'
        for cmd in (['test','!','-x',str(work/'store')],['test','!','-w',str(work/'view'/'sensors')],*[c for name in public['files'] for c in (['test','-r',str(work/'view'/name)],['test','!','-w',str(work/'view'/name)])]):
            subprocess.run(['runuser','-u',user,'--',*cmd],check=True)
        (out/'isolation.txt').write_text('PASS: reference store inaccessible; sensor/calibration view read-only; raw files removed\n')
        write(out/'cache-receipt.json',dict(contract_key=spec['contract_key'],cold_publish=True,warm_restore=True,reference_excluded=True,verified_payload=True,scope='runner-local candidate'))
        result.update(normalization_pass=True,reference_isolation_pass=True,contract_key=spec['contract_key'],counts=spec['sequence_lock']['counts'])
    except Exception as e:
        # No private path, payload or credential in error evidence.
        result['failure_type']=type(e).__name__
        if isinstance(e,ValueError) and any(str(e).startswith(x) for x in ('rclone ','source lock ','missing or unsupported','acquisition disk','unpack disk','normalization disk','ROS2 semantic','unexpected organized','ROS1 selected','raw ROS1','calibration YAML')):result['failure_reason']=str(e)
        raise RuntimeError('candidate normalization failed: '+str(result.get('failure_reason',result['failure_type']))) from None
    finally:write(out/'qualification.json',result)
def main():
    p=argparse.ArgumentParser();p.add_argument('--request',type=Path,default=REQUEST);p.add_argument('--out',type=Path,default=OUT);p.add_argument('--work',type=Path,default=Path('candidate-work'));p.add_argument('--plan-only',action='store_true');a=p.parse_args()
    r=read(a.request);spec=resolve(r);write(a.out/'resolved-plan.json',dict(r,candidate_spec=spec))
    if not a.plan_only:
        execute(r,spec,a.out,a.work,os.environ.pop('GDRIVE_RCLONE_CONFIG',''))
if __name__=='__main__':main()
