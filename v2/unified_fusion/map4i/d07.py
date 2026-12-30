"""D07 source-locked candidate intake. Query sensor execution and map/reference
qualification are separate jobs. Do not promote map frame, IMU calibration or GNSS.
"""
import collections,csv,hashlib,json,os,sqlite3,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
MAG=Path('mag-recipe/v2/data/mag4d').resolve()
sys.path[:0]=[str(MAG),str(MAG.parent/'plugins')]
from contract_loader import load
from gdrive import acquire
Q='circle_day_fwd_rev_02';M='circle_day_fwd_rev_06'
def read(p):return json.loads(p.read_text())
def write(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def acquire_locked(kind,private,out):
    lock=read(H/'D07_SOURCE_LOCK.json');assert lock['stage']=='E05-A-D07-R4' and not lock['promotion'] and lock['full_query_bag_downloaded']
    source=read(MAG/'expansion-lock.json')['source'];pfx=f'bags/{Q}/'
    files=[x for x in lock['files'] if x['path'].startswith(pfx)==(kind=='query')]
    assert len(files)==(2 if kind=='query' else 3)
    private.mkdir(mode=0o700,parents=True);out.mkdir(parents=True,exist_ok=True)
    paths=acquire(source,files,private/'download',os.environ.pop('RCLONE_SECRET'),lambda x:write(out/'verified-source-locks.json',x))
    assert len(paths)==len(files)
    return lock,paths
def stats(x):
    a=np.asarray(x,float);a=a[np.isfinite(a)]
    return dict(n=len(a),min=float(a.min()),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max())) if len(a) else None
def query(private,out):
    from rosbags.typesys import Stores,get_typestore
    from contract_normalizer import convert
    _,docs=load(MAG);lock,paths=acquire_locked('query',private,out)
    src=paths[f'bags/{Q}/{Q}_0.db3'];store=get_typestore(Stores.ROS2_JAZZY)
    topics={};ts=collections.defaultdict(list);record_delta=collections.defaultdict(list);norms=[];gyro=[];statuses=collections.Counter();gnss_count=0
    with sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db,(out/'gnss-observations.csv').open('w') as f:
        for name,typ,count in db.execute('SELECT t.name,t.type,count(m.id) FROM topics t LEFT JOIN messages m ON t.id=m.topic_id GROUP BY t.id'):
            topics[name]=dict(type=typ,count=count)
        assert topics['/livox/lidar']['count']==lock['actual_lidar_count']==8222 and topics['/livox/imu']['count']>100000
        w=csv.writer(f);w.writerow(('header_ns','record_ns','lat','lon','alt','status','cov_type','var_e','var_n','var_u','valid_cov'))
        for name,typ,record,data in db.execute("SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN ('/livox/imu','/ublox_gps_node/fix') ORDER BY m.timestamp,m.id"):
            msg=store.deserialize_cdr(data,typ);t=int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
            ts[name].append(t);record_delta[name].append((record-t)/1e6)
            if name=='/livox/imu':
                a=msg.linear_acceleration;v=msg.angular_velocity;norms.append(np.linalg.norm([a.x,a.y,a.z]));gyro.append(np.linalg.norm([v.x,v.y,v.z]))
            else:
                gnss_count+=1;status=int(msg.status.status);statuses[str(status)]+=1
                cov=np.asarray(msg.position_covariance).reshape(3,3);xyz=[msg.latitude,msg.longitude,msg.altitude]
                valid=bool(status>=0 and msg.position_covariance_type>0 and np.isfinite(xyz).all() and abs(xyz[0])<=90 and abs(xyz[1])<=180 and np.isfinite(cov).all() and np.allclose(cov,cov.T) and np.linalg.eigvalsh(cov).min()>0)
                w.writerow((t,record,*xyz,status,msg.position_covariance_type,*cov.diagonal(),int(valid)))
    assert len(norms)==topics['/livox/imu']['count']
    time_audit={k:dict(count=len(v),first_ns=v[0],last_ns=v[-1],nonmonotonic=int(np.sum(np.diff(v)<=0)),gap_ms=stats(np.diff(v)/1e6),record_minus_header_ms=stats(record_delta[k])) for k,v in ts.items()}
    # Sensor-only consumer view, no GPS or map/reference input. Candidate scale is historical MAG4D contract.
    view=private/'view';view.mkdir();a=convert(src,view/'sensors');assert a['counts']['/livox/lidar']==8222 and a['counts']['/livox/imu']==len(norms)
    assert set(a['counts'])=={'/livox/lidar','/livox/imu'} and a['counts']==a['readback_counts']
    cal=dict(verified=False,lidar_imu_transform=docs['calibration-source.json']['T_imu_lidar'],imu_acceleration_unit='m/s^2',
        imu_scale_candidate=docs['sensor-contract.json']['imu']['scale'],pose_frame_verified=False)
    write(view/'calibration.json',cal)
    manifest={p.relative_to(view).as_posix():dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(view.rglob('*')) if p.is_file()}
    report=dict(stage='Map-4I-D07-source',dataset='mag4d',query=Q,map_source=M,topic_inventory=topics,normalization=a,source_time_audit=time_audit,
        raw_IMU_acc_norm=stats(norms),raw_IMU_gyro_norm=stats(gyro),gnss_count=gnss_count,gnss_status=dict(statuses),gnss_mode='standalone_nominal',
        gnss_lever_arm_verified=False,hard_sync_verified=False,consumer_files=manifest,reference_downloaded=False,gnss_in_lio_view=False,
        formal_accuracy=False,promotion=False)
    write(out/'query-report.json',report);print(json.dumps(report,indent=2))
    # The source is hash-locked; only normalized sensor view is needed for replay.
    src.unlink()
    for p in view.rglob('*'):p.chmod(0o755 if p.is_dir() else 0o444)
    view.chmod(0o555);private.chmod(0o711)
def verify_view(private,out):
    view=private/'view';expected=read(out/'query-report.json')['consumer_files']
    actual={p.relative_to(view).as_posix():dict(bytes=p.stat().st_size,sha256=sha(p)) for p in sorted(view.rglob('*')) if p.is_file()}
    assert actual==expected
    write(out/'view-after.json',dict(exact=True,consumer_files=actual))
def map_assets(private,out):
    from plyfile import PlyData
    from scipy.spatial import cKDTree
    lock,paths=acquire_locked('map',private,out)
    p=paths[f'maps/{M}.ply'];ply=PlyData.read(p);v=ply['vertex'].data
    xyz=np.column_stack([v[k] for k in 'xyz']).astype(float);assert len(xyz)>1000 and np.isfinite(xyz).all()
    rows={}
    for seq in (Q,M):
        f=paths[f'poses/{seq}.csv']
        a=np.array([[float(r[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for r in csv.DictReader(f.open())])
        assert len(a)>100 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
        lo,hi=xyz.min(0),xyz.max(0);pos=a[:,1:4]
        rows[seq]=dict(n=len(a),first_s=float(a[0,0]),last_s=float(a[-1,0]),position_min=pos.min(0).tolist(),position_max=pos.max(0).tolist(),
            quaternion_norm=stats(np.linalg.norm(a[:,4:],axis=1)),inside_native_map_bbox=int(np.all((pos>=lo)&(pos<=hi),axis=1).sum()),
            nearest_nominal_map_vertex_m=stats(cKDTree(xyz).query(pos,k=1)[0]))
        # Reference files only leave the isolated map job, never supplied to LIO.
        import shutil
        shutil.copyfile(f,out/f'{seq}.csv')
    assert rows[Q]['n']==lock['reference_rows']==8221
    report=dict(stage='Map-4I-D07-map-assets',dataset='mag4d',map_source=M,query=Q,map_sha256=sha(p),
        map_vertices=len(xyz),map_bounds_min=xyz.min(0).tolist(),map_bounds_max=xyz.max(0).tolist(),pose_file_diagnostics=rows,
        geometry_check_only=True,map_frame_verified=False,reference_independent=False,formal_accuracy=False,promotion=False)
    write(out/'map-report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':{'query':query,'verify':verify_view,'map':map_assets}[sys.argv[1]](*map(Path,sys.argv[2:]))
