"""Full-sequence timestamp and IMU scale diagnostics, no inferred calibration."""
import sqlite3,numpy as np
from rosbags.typesys import Stores,get_typestore
def stats(x):
    a=np.asarray(x,dtype=float)
    a=a[np.isfinite(a)]
    return dict(count=len(a),quantiles=np.quantile(a,[0,.01,.5,.99,1]).tolist()) if len(a) else dict(count=0)
def inspect(path):
    store=get_typestore(Stores.ROS2_JAZZY)
    out={}
    imu_headers=[]; scans=[]
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for tid,name,typ in db.execute('SELECT id,name,type FROM topics'):
            headers=[]; delays=[]; acc=[]; gyro=[]; spans=[]; first=[]; last=[]; invalid=0; reversed_points=0
            for stamp,data in db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id',(tid,)):
                m=store.deserialize_cdr(data,typ)
                h=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
                headers.append(h);delays.append((stamp-h)*1e-9)
                if name=='/livox/lidar':
                    f=next(f for f in m.fields if f.name=='timestamp')
                    if f.datatype!=8 or f.count!=1 or m.height!=1 or m.is_bigendian or f.offset+8>m.point_step: raise ValueError('unsupported timestamp layout')
                    t=np.ndarray((int(m.width),),dtype='<f8',buffer=m.data,offset=int(f.offset),strides=(int(m.point_step),))
                    invalid+=int((~np.isfinite(t)).sum())
                    if not len(t) or not np.isfinite(t).all(): continue
                    lo=float(t.min());hi=float(t.max())
                    spans.append(hi-lo);first.append(lo-h*1e-9);last.append(hi-h*1e-9)
                    reversed_points+=int((np.diff(t)<0).sum())
                    scans.append((h,lo,hi))
                elif name=='/livox/imu':
                    acc.append(np.linalg.norm([getattr(m.linear_acceleration,k) for k in 'xyz']))
                    gyro.append(np.linalg.norm([getattr(m.angular_velocity,k) for k in 'xyz']))
                    imu_headers.append(h)
            out[name]=dict(count=len(headers),header_interval_s=stats(np.diff(np.asarray(headers,dtype=np.int64))*1e-9),record_minus_header_s=stats(delays),nonincreasing_headers=int((np.diff(headers)<=0).sum()))
            if spans: out[name].update(raw_point_span=stats(spans),raw_min_minus_header_seconds=stats(first),raw_max_minus_header_seconds=stats(last),nonfinite_point_times=invalid,point_time_reversals=reversed_points,first_raw_range=list(scans[0]),last_raw_range=list(scans[-1]))
            if acc: out[name].update(acceleration_norm=stats(acc),gyro_norm=stats(gyro))
    if imu_headers and scans:
        a=np.sort(np.asarray(imu_headers,dtype=np.int64))
        h=np.asarray([s[0] for s in scans],dtype=np.int64)
        i=np.searchsorted(a,h).clip(1,len(a)-1)
        out['lidar_imu_header_nearest_s']=stats(np.minimum(abs(a[i]-h),abs(a[i-1]-h))*1e-9)
    return out
