"""RTK ROS2 field identity: strict ordered record stamps, schemas and ALL decoded fields.

Original CDR hashes remain diagnostic. Ignore only serialization representation
(e.g. alignment padding), never message fields. No algorithm or evaluator import.
"""
import argparse,hashlib,json,sqlite3,struct
from pathlib import Path
from bag_logical import need,sha,blob,canon,write
VERSION='ros2-rtk-semantic-v2'
SCHEMAS={
 'sensor_msgs/msg/Imu':('header','orientation','orientation_covariance','angular_velocity','angular_velocity_covariance','linear_acceleration','linear_acceleration_covariance'),
 'sensor_msgs/msg/NavSatFix':('header','status','latitude','longitude','altitude','position_covariance','position_covariance_type'),
 'livox_ros_driver2/msg/CustomMsg':('header','timebase','point_num','lidar_id','rsvd','points')}
def fields(m,names):
    need(set(m.get_fields_and_field_types())==set(names),'unrecognized ROS message fields: '+type(m).__name__)
def vec(m,keys):
    fields(m,keys);return [getattr(m,k) for k in keys]
def payload(m,typ):
    fields(m,SCHEMAS[typ]);h=m.header
    fields(h,('stamp','frame_id'));fields(h.stamp,('sec','nanosec'))
    need(0<=h.stamp.nanosec<10**9,'invalid ROS header time')
    frame=h.frame_id.encode('utf-8')
    out=bytearray(struct.pack('<iIQ',h.stamp.sec,h.stamp.nanosec,len(frame)));out.extend(frame)
    if typ=='sensor_msgs/msg/Imu':
        for k,keys in [('orientation',('x','y','z','w')),('angular_velocity',('x','y','z')),('linear_acceleration',('x','y','z'))]:
            values=vec(getattr(m,k),keys);cov=getattr(m,k+'_covariance');need(len(cov)==9,'wrong IMU covariance length')
            out.extend(struct.pack('<'+'d'*(len(keys)+9),*values,*cov))
    elif typ=='sensor_msgs/msg/NavSatFix':
        fields(m.status,('status','service'));need(len(m.position_covariance)==9,'wrong GNSS covariance length')
        out.extend(struct.pack('<bH12dB',m.status.status,m.status.service,m.latitude,m.longitude,m.altitude,*m.position_covariance,m.position_covariance_type))
    else:
        need(len(m.rsvd)==3 and m.point_num==len(m.points) and m.point_num>0,'invalid Livox count or reserved fields')
        out.extend(struct.pack('<QIB3BQ',m.timebase,m.point_num,m.lidar_id,*m.rsvd,len(m.points)))
        fields(m.points[0],('offset_time','x','y','z','reflectivity','tag','line'))
        pack=struct.Struct('<IfffBBB').pack
        # One homogeneous sequence of CustomPoint; every point and all its fields.
        out.extend(b''.join(pack(p.offset_time,p.x,p.y,p.z,p.reflectivity,p.tag,p.line) for p in m.points))
    return out
def audit(root,decoder=None):
    if decoder is None:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        types={k:get_message(k) for k in SCHEMAS}
        decoder=lambda b,t:deserialize_message(b,types[t])
    root=Path(root);ds=sorted(root.glob('*.db3'));need(len(ds)==1 and (root/'metadata.yaml').is_file(),'single finalized DB3 required')
    need(not any(root.glob('*.db3-wal')) and not any(root.glob('*.db3-journal')),'unfinalized bag')
    p=ds[0];total=hashlib.sha256();raw=hashlib.sha256();blob(total,VERSION.encode());by={}
    with sqlite3.connect(p.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        con.row_factory=sqlite3.Row
        topics={}
        for row in con.execute('select * from topics'):
            a=dict(row);i=a.pop('id');n=a['name'];need(i not in topics and n not in by and a['type'] in SCHEMAS and a['serialization_format']=='cdr','unsupported or duplicate topic')
            topics[i]=a;by[n]=dict(schema=a,count=0,first=None,last=None,sem=hashlib.sha256(),cdr=hashlib.sha256())
            for k in ('sem','cdr'):blob(by[n][k],canon(a))
        need(len(topics)==3 and {a['type'] for a in topics.values()}==set(SCHEMAS),'expected exactly three RTK streams')
        blob(total,canon(sorted(topics.values(),key=lambda a:a['name'])))
        prev=None;count=0
        for i,tid,t,b in con.execute('select id,topic_id,timestamp,data from messages order by id'):
            need((prev is None or i>prev) and tid in topics and isinstance(t,int) and isinstance(b,bytes),'invalid message row');prev=i
            n=topics[tid]['name'];x=by[n];m=decoder(b,x['schema']['type']);v=payload(m,x['schema']['type']);ts=struct.pack('<q',t)
            for h,content in ((total,v),(raw,b)):
                blob(h,n.encode());h.update(ts);blob(h,content)
            for k,content in (('sem',v),('cdr',b)):
                x[k].update(ts);blob(x[k],content)
            x['count']+=1;count+=1;x['first']=t if x['first'] is None else min(t,x['first']);x['last']=t if x['last'] is None else max(t,x['last'])
    need(count>0 and all(x['count'] for x in by.values()),'empty topic')
    result={n:dict(schema=x['schema'],count=x['count'],first_record_ns=x['first'],last_record_ns=x['last'],ordered_sha256=x['sem'].hexdigest()) for n,x in by.items()}
    return dict(version=VERSION,file=p.name,file_sha256=sha(p),metadata_sha256=sha(root/'metadata.yaml'),logical=dict(ordered_global_sha256=total.hexdigest(),message_count=count,topics=result),cdr=dict(ordered_global_sha256=raw.hexdigest(),ordered_topic_sha256={n:x['cdr'].hexdigest() for n,x in by.items()}))
def compare(a,b):
    ok=a['version']==b['version']==VERSION and a['metadata_sha256']==b['metadata_sha256'] and a['logical']==b['logical']
    return dict(version=VERSION,logical_equal=ok,byte_equal=a['file_sha256']==b['file_sha256'],cdr_equal=a['cdr']==b['cdr'],per_topic_semantic_equal={k:v==b['logical']['topics'].get(k) for k,v in a['logical']['topics'].items()},first=a,second=b)
def main():
    p=argparse.ArgumentParser();s=p.add_subparsers(dest='action',required=True)
    a=s.add_parser('snapshot');a.add_argument('--bag',required=True);a.add_argument('--out',required=True)
    a=s.add_parser('compare');a.add_argument('--first',required=True);a.add_argument('--second',required=True);a.add_argument('--out',required=True);r=p.parse_args()
    if r.action=='snapshot':write(r.out,audit(r.bag))
    else:
        v=compare(json.loads(Path(r.first).read_text()),json.loads(Path(r.second).read_text()));write(r.out,v);need(v['logical_equal'],'independent decoded fields differ')
if __name__=='__main__':main()
