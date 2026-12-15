"""Discover the recorded Livox stream by ROS message schema, then normalize.
Never synthesize point times or quality tags. PC2 conversion is restricted to
the standard Livox ROS Driver 2 layout and validated absolute ns timestamps
or explicitly named uint32 offset_time. Other layouts fail with evidence.
"""
import json,math
from pathlib import Path
import numpy as np
CUSTOM={'livox_ros_driver/msg/CustomMsg','livox_ros_driver2/msg/CustomMsg'}
PC2='sensor_msgs/msg/PointCloud2'
def ns(s):return int(s.sec)*10**9+int(s.nanosec)
def choose(reader,E,duration):
    inventory=[dict(topic=c.topic,type=c.msgtype,count=c.msgcount,definition=c.msgdef.data) for c in reader.connections]
    (E/'raw_topic_inventory.json').write_text(json.dumps(inventory,indent=2))
    print('Raw topic inventory:',json.dumps([{k:v for k,v in r.items() if k!='definition'} for r in inventory]),flush=True)
    active=[c for c in reader.connections if c.msgcount>0]
    def livox(c):
        return c.msgtype in CUSTOM or (c.msgtype==PC2 and ('livox' in c.topic.lower() or 'mid360' in c.topic.lower()))
    choices=[c for c in active if livox(c)]
    if not choices:
        # MSN-DE has one MID-360. A renamed sole PC2 candidate still must
        # pass the strict native Livox field and timing checks below.
        choices=[c for c in active if c.msgtype==PC2]
    preferred=[c for c in choices if c.topic=='/livox/lidar']
    # If a single recorded publisher spans multiple connections of the same
    # type, retain all of them. Never silently merge different LiDAR topics.
    group=lambda cs:{(c.topic,c.msgtype) for c in cs}
    if preferred:
        assert len(group(preferred))==1,'ambiguous primary Livox topic schemas'
        picked=preferred
    else:
        assert len(group(choices))==1,f'no unique compatible Livox topic: {group(choices)}'
        picked=choices
    topic,typ=next(iter(group(picked)));expected=sum(c.msgcount for c in picked)
    info=dict(source_topic=topic,source_type=typ,source_connections=len(picked),source_count=expected,
              rate_per_bag_second=expected/duration,target_topic='/rtk/livox_lidar',target_type='livox_ros_driver2/msg/CustomMsg')
    (E/'lidar_mapping.json').write_text(json.dumps(info,indent=2))
    assert expected>=100 and 8<=expected/duration<=12,'LiDAR count/rate inconsistent with full MID-360 sequence'
    # Inspect actual recorded frames before committing a large conversion.
    times=[];sample=[]
    for c,t,raw in reader.messages(connections=picked):
        m=reader.deserialize(raw,c.msgtype);h=ns(m.header.stamp)
        if typ==PC2:
            fields=[dict(name=f.name,offset=f.offset,datatype=f.datatype,count=f.count) for f in m.fields]
            s=dict(header_ns=h,record_ns=t,width=m.width,height=m.height,point_step=m.point_step,fields=fields)
            # Record field inventory even when no safe conversion is possible.
            sample.append(s);(E/'lidar_schema_samples.json').write_text(json.dumps(sample,indent=2))
            a,off=pc2_arrays(m);s.update(points=len(a),offset_min_ns=int(off.min()),offset_max_ns=int(off.max()))
        else:
            assert m.point_num==len(m.points) and m.point_num>=10
            assert abs(int(m.timebase)-h)<=2_000_000,'CustomMsg timebase/header mismatch'
            o=[int(q.offset_time) for q in m.points]
            s=dict(header_ns=h,record_ns=t,points=len(o),offset_min_ns=min(o),offset_max_ns=max(o),timebase_minus_header_ns=int(m.timebase)-h)
            sample.append(s)
        times.append(h)
        if len(sample)>=12:break
    (E/'lidar_schema_samples.json').write_text(json.dumps(sample,indent=2))
    assert len(sample)>=10 and np.all(np.diff(times)>0),'missing/nonmonotonic LiDAR samples'
    interval=float(np.median(np.diff(times))/1e9)
    assert .07<=interval<=.13,'unexpected LiDAR scan period'
    assert all(20_000_000<=x['offset_max_ns']<=200_000_000 for x in sample),'point offsets not consistent with 10 Hz scans'
    info['scan_period_median_s']=interval
    info['representation']='native custom fields and timebase preserved' if typ in CUSTOM else 'Livox PC2 fields decoded; absolute ns minus header (or native uint32 offset_time)'
    (E/'lidar_mapping.json').write_text(json.dumps(info,indent=2))
    print('Verified LiDAR mapping:',json.dumps(info),flush=True)
    return picked,info

def pc2_arrays(m):
    # Standard Livox driver2 PC2 declares x/y/z/intensity float32, tag/line
    # uint8 and timestamp float64 absolute nanoseconds. Confirm the complete
    # schema and values rather than guessing time units from the topic name.
    fs={str(f.name):f for f in m.fields}
    tkey='offset_time' if 'offset_time' in fs else 'timestamp'
    ikey='intensity' if 'intensity' in fs else 'reflectivity'
    fmt={'x':(7,'f4'),'y':(7,'f4'),'z':(7,'f4'),
         ikey:(fs[ikey].datatype,'f4' if fs[ikey].datatype==7 else 'u1') if ikey in fs else (7,'f4'),
         'tag':(2,'u1'),'line':(2,'u1'),tkey:((6,'u4') if tkey=='offset_time' else (8,'f8'))}
    assert ikey in fs and fs[ikey].datatype in (2,7),'point reflectivity/intensity must be uint8 or integer-valued float32'
    names=list(fmt)
    assert all(k in fs and fs[k].count==1 and fs[k].datatype==fmt[k][0] for k in names),'unsupported Livox PC2 field schema; no timestamps/tags fabricated'
    assert m.height>0 and m.width>=10 and m.row_step>=m.width*m.point_step and len(m.data)==m.row_step*m.height
    endian='>' if m.is_bigendian else '<'
    sizes=[np.dtype(fmt[k][1]).itemsize for k in names]
    assert all(0<=fs[k].offset<=m.point_step-size for k,size in zip(names,sizes))
    dtype=np.dtype(dict(names=names,formats=[endian+fmt[k][1] for k in names],offsets=[int(fs[k].offset) for k in names],itemsize=int(m.point_step)))
    a=np.ndarray((int(m.height),int(m.width)),dtype=dtype,buffer=np.asarray(m.data,dtype=np.uint8),strides=(int(m.row_step),int(m.point_step))).reshape(-1)
    assert all(np.isfinite(a[k]).all() for k in ['x','y','z',ikey,tkey])
    intensity=a[ikey];assert np.all((intensity>=0)&(intensity<=255)) and np.all(intensity==np.rint(intensity)),'non-native reflectivity; refuse lossy mapping'
    if tkey=='timestamp':
        # Driver2 publishes absolute nanoseconds in a double. Use integer
        # subtraction after rounding, allowing only float64 epoch quantization.
        raw=a[tkey].astype(np.float64);h=ns(m.header.stamp)
        assert np.all(np.abs(raw-float(h))<=2e8),'PC2 timestamp not absolute ns near header'
        off=np.rint(raw).astype(np.int64)-h
        assert off.min()>=-512,'timestamp precedes scan timebase beyond floating-point quantization'
        off=np.maximum(off,0)
    else:off=a[tkey].astype(np.int64)
    assert off.min()<=2_000_000 and 20_000_000<=off.max()<=200_000_000,'unverified point offset times'
    assert np.all(np.diff(off)>=-512),'PC2 point times nonmonotonic'
    return a,off

def to_custom(m,typ,header,T):
    target='livox_ros_driver2/msg/CustomMsg';pt=T['livox_ros_driver2/msg/CustomPoint']
    if typ in CUSTOM:
        assert m.point_num==len(m.points) and m.point_num>=10
        points=[pt(int(q.offset_time),float(q.x),float(q.y),float(q.z),int(q.reflectivity),int(q.tag),int(q.line)) for q in m.points]
        return T[target](header,int(m.timebase),int(m.point_num),int(m.lidar_id),np.asarray(m.rsvd,dtype=np.uint8),points)
    a,off=pc2_arrays(m);ikey='intensity' if 'intensity' in a.dtype.names else 'reflectivity'
    points=[pt(int(t),float(x),float(y),float(z),int(i),int(tag),int(line))
            for t,x,y,z,i,tag,line in zip(off,a['x'],a['y'],a['z'],a[ikey],a['tag'],a['line'])]
    # PC2 has no lidar_id/rsvd; these unused transport fields are explicitly
    # zero initialized for one verified physical Livox topic. Per-point data
    # and frame timestamps retain recorded values.
    return T[target](header,ns(m.header.stamp),len(points),0,np.zeros(3,dtype=np.uint8),points)
