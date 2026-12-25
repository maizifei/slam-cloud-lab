"""Candidate LIO normalization; no calibration or catalog promotion."""
import sqlite3,numpy as np
from rosbags.typesys import Stores,get_typestore
from rosbags.rosbag2 import Writer,Reader
from pathlib import Path
from contract_loader import load
def convert(src,dst):
    _,docs=load(Path(__file__).resolve().parent)
    scale=docs['sensor-contract.json']['imu']['scale']
    store=get_typestore(Stores.ROS2_JAZZY)
    counts={'/livox/lidar':0,'/livox/imu':0,'/ublox_gps_node/fix':0}
    valid_gnss=0;gnss_times=[]
    ranges=[]; imu=[]; max_start_error=0
    with sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db, Writer(dst,version=9) as writer:
        con={name:writer.add_connection(name,typ,typestore=store) for name,typ in db.execute('SELECT name,type FROM topics') if name in counts}
        for name,typ,record,data in db.execute("SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id WHERE t.name IN ('/livox/lidar','/livox/imu','/ublox_gps_node/fix') ORDER BY m.timestamp,m.id"):
            m=store.deserialize_cdr(data,typ)
            h=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
            if name=='/livox/imu':
                for k in 'xyz': setattr(m.linear_acceleration,k,float(getattr(m.linear_acceleration,k))*scale)
                m.linear_acceleration_covariance=m.linear_acceleration_covariance.copy()
                if m.linear_acceleration_covariance[0]>=0: m.linear_acceleration_covariance*=scale**2
                imu.append(h)
            elif name=='/ublox_gps_node/fix':
                cov=np.asarray(m.position_covariance).reshape(3,3)
                valid_gnss+=int(m.status.status>=0 and m.position_covariance_type>0 and np.isfinite([m.latitude,m.longitude,m.altitude]).all() and abs(m.latitude)<=90 and abs(m.longitude)<=180 and np.isfinite(cov).all() and np.allclose(cov,cov.T) and np.min(np.linalg.eigvalsh(cov))>0)
                gnss_times.append(h)
            else:
                f=next(f for f in m.fields if f.name=='timestamp')
                if (f.datatype,f.count,m.height,m.is_bigendian)!=(8,1,1,False): raise ValueError('unsupported point time')
                t=np.ndarray((int(m.width),),dtype='<f8',buffer=m.data,offset=int(f.offset),strides=(int(m.point_step),))
                if not len(t) or not np.isfinite(t).all(): raise ValueError('invalid point times')
                lo,hi=int(t.min()),int(t.max())
                max_start_error=max(max_start_error,abs(lo-h))
                if abs(lo-h)>2_000_000 or not 90_000_000<=hi-lo<=110_000_000: raise ValueError('scan time contract mismatch')
                ranges.append((lo,hi))
            writer.write(con[name],record,store.serialize_cdr(m,typ))
            counts[name]+=1
    actual={}; prev=None
    with Reader(dst) as reader:
        for c,t,data in reader.messages():
            if prev is not None and t<prev: raise ValueError('record order')
            prev=t
            m=store.deserialize_cdr(data,c.msgtype)
            actual[c.topic]=actual.get(c.topic,0)+1
    if actual!=counts: raise ValueError('readback count mismatch')
    imu_min,imu_max=min(imu),max(imu)
    assert gnss_times and all(a<b for a,b in zip(gnss_times,gnss_times[1:]))
    return dict(valid_gnss=valid_gnss,gnss_policy='preserve all raw observations; filter at algorithm boundary',counts=counts,readback_counts=actual,imu_scale=scale,point_time='absolute_epoch_ns_float64_preserved',header='scan_start_candidate',record_time='preserved',max_scan_start_error_ns=max_start_error,imu_coverage=dict(scans=len(ranges),fully_bracketed=sum(imu_min<=lo and hi<=imu_max for lo,hi in ranges)),calibration_verified=False,promotion=False)
