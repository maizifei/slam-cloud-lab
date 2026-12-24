"""Bounded CDR semantic probe using ROS message definitions via rosbags."""
import sqlite3,collections,math
from rosbags.typesys import Stores,get_typestore
def inspect(path):
    store=get_typestore(Stores.ROS2_JAZZY)
    result={}
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        for tid,name,typ in db.execute('SELECT id,name,type FROM topics'):
            n=db.execute('SELECT count(*) FROM messages WHERE topic_id=?',(tid,)).fetchone()[0]
            samples=[]
            for offset in sorted({0,n//2,n-1}):
                if offset<0: continue
                stamp,data=db.execute('SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp,id LIMIT 1 OFFSET ?',(tid,offset)).fetchone()
                m=store.deserialize_cdr(data,typ)
                h=m.header
                item=dict(frame_id=h.frame_id,header_ns=int(h.stamp.sec)*10**9+int(h.stamp.nanosec),record_ns=stamp)
                if typ.endswith('/PointCloud2'):
                    item.update(width=int(m.width),height=int(m.height),point_step=int(m.point_step),row_step=int(m.row_step),bigendian=bool(m.is_bigendian),fields=[dict(name=f.name,offset=int(f.offset),datatype=int(f.datatype),count=int(f.count)) for f in m.fields],payload_bytes=len(m.data))
                elif typ.endswith('/Imu'):
                    item.update(acceleration_norm=math.sqrt(sum(float(getattr(m.linear_acceleration,k))**2 for k in 'xyz')),angular_velocity_norm=math.sqrt(sum(float(getattr(m.angular_velocity,k))**2 for k in 'xyz')),orientation_covariance_first=float(m.orientation_covariance[0]))
                elif typ.endswith('/Image'):
                    item.update(width=int(m.width),height=int(m.height),encoding=m.encoding,step=int(m.step))
                samples.append(item)
            result[name]=dict(type=typ,count=n,samples=samples)
    return result
