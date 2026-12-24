"""Reference/map candidate qualification; no independence or CRS claims."""
import csv,sqlite3,numpy as np
from rosbags.typesys import Stores,get_typestore
def inspect(db_path,pose_path,map_path):
    with pose_path.open() as f:
        r=csv.DictReader(f)
        a=np.array([[float(row[k]) for k in ('timestamp','x','y','z','qx','qy','qz','qw')] for row in r])
    if not np.isfinite(a).all() or not (np.diff(a[:,0])>0).all(): raise ValueError('reference invalid')
    qerr=float(np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1)))
    if qerr>1e-5: raise ValueError('quaternion norm')
    store=get_typestore(Stores.ROS2_JAZZY)
    ends=[]; starts=[]
    with sqlite3.connect(db_path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for data, in db.execute("SELECT m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name='/livox/lidar' ORDER BY m.timestamp,m.id"):
            m=store.deserialize_cdr(data,'sensor_msgs/msg/PointCloud2')
            f=next(f for f in m.fields if f.name=='timestamp')
            t=np.ndarray((int(m.width),),dtype='<f8',buffer=m.data,offset=int(f.offset),strides=(int(m.point_step),))
            ends.append(float(t.max())*1e-9)
            starts.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
    if len(a)!=len(ends): raise ValueError('reference count mismatch')
    end_err=float(np.max(abs(a[:,0]-ends)))
    if end_err>2e-6: raise ValueError('reference scan end mismatch')
    with map_path.open('rb') as f:
        lines=[]
        for _ in range(256):
            line=f.readline(4096).decode('ascii').strip()
            lines.append(line)
            if line=='end_header': break
        if lines[-1]!='end_header' or 'format binary_little_endian 1.0' not in lines or [x for x in lines if x.startswith('property ')]!=['property double x','property double y','property double z']: raise ValueError('PLY layout')
        n=int(next(x for x in lines if x.startswith('element vertex ')).split()[-1])
        offset=f.tell()
    if map_path.stat().st_size-offset!=n*24: raise ValueError('PLY payload mismatch')
    xyz=np.memmap(map_path,dtype='<f8',mode='r',offset=offset,shape=(n,3))
    if not np.isfinite(xyz).all(): raise ValueError('nonfinite map')
    origin=np.floor(a[0,1:4]/100)*100
    local=xyz-origin
    ref=a[:,1:4]-origin
    error=float(np.max(abs(local.astype(np.float32).astype(np.float64)-local)))
    raw_error=float(np.max(abs(xyz.astype(np.float32).astype(np.float64)-xyz)))
    lo=local.min(axis=0);hi=local.max(axis=0)
    return dict(reference_count=len(a),max_quaternion_norm_error=qerr,max_scan_end_error_s=end_err,median_scan_start_error_s=float(np.median(abs(a[:,0]-starts))),map_vertices=n,map_extent_m=(hi-lo).tolist(),reference_extent_m=np.ptp(ref,axis=0).tolist(),reference_inside_map_bbox_fraction=float(np.mean(np.all((ref>=lo)&(ref<=hi),axis=1))),float32_raw_max_error_m=raw_error,float32_local_max_error_m=error,origin_policy='floor first reference position to 100m grid; diagnostic only, never estimator initialization',crs_verified=False,independence_verified=False,promotion=False)
