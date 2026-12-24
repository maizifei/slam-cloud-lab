"""Algorithm-neutral replay timing audit on the qualified sensor view."""
import sqlite3,numpy as np
from rosbags.typesys import Stores,get_typestore
def inspect(db):
    store=get_typestore(Stores.ROS2_JAZZY)
    imu=[]; scans=[]
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        for name,typ,record,data in c.execute('SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id ORDER BY m.timestamp,m.id'):
            m=store.deserialize_cdr(data,typ)
            h=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
            if name=='/livox/imu': imu.append((h,record))
            else:
                f=next(f for f in m.fields if f.name=='timestamp')
                t=np.ndarray((int(m.width),),dtype='<f8',buffer=m.data,offset=int(f.offset),strides=(int(m.point_step),))
                lo,hi=int(t.min()),int(t.max())
                rel=t-lo
                if not np.isfinite(rel).all() or rel.min()<0 or rel.max()>110000000: raise ValueError('relative time')
                scans.append((lo,hi,record))
    a=np.array(imu,dtype=np.int64); s=np.array(scans,dtype=np.int64)
    if not (np.diff(a[:,0])>0).all(): raise ValueError('IMU order')
    idx=np.searchsorted(a[:,0],s[:,1])
    valid=(s[:,0]>=a[0,0])&(idx<len(a))
    ready=np.maximum(s[valid,2],a[idx[valid],1])
    return dict(scans=len(s),imu=len(a),covered=int(valid.sum()),uncovered_indices=np.flatnonzero(~valid).tolist(),imu_arrives_after_scan_record=int((a[idx[valid],1]>s[valid,2]).sum()),ready_delay_ms=np.quantile((ready-s[valid,2])*1e-6,[0,.5,.99,1]).tolist(),relative_ns_range=[0,int((s[:,1]-s[:,0]).max())],calibration_verified=False,algorithm_compatibility_verified=False,promotion=False)
