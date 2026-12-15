"""Campus03 native PointCloud2 adapter (observed x/y/z/intensity/time/ring).
Verify point time units and header anchor against scan cadence and bag/IMU
clock relationship. Preserve native fields; never synthesize Livox tag.
Super-LIO's VELO16 parser consumes generic XYZIT, not Velodyne calibration.
"""
import json
import numpy as np
PC2='sensor_msgs/msg/PointCloud2'
FIELD_NAMES=['x','y','z','intensity','time','ring']
SCALES={'seconds':1.,'milliseconds':1e-3,'microseconds':1e-6,'nanoseconds':1e-9}
EXPECTED={k:(7,'f4') for k in FIELD_NAMES[:-1]}|{'ring':(4,'u2')}
def ns(s):return int(s.sec)*10**9+int(s.nanosec)
def arrays(m):
    fs={str(f.name):f for f in m.fields}
    assert set(fs)==set(FIELD_NAMES),'unexpected native PC2 fields'
    assert all(fs[k].count==1 and fs[k].datatype==EXPECTED[k][0] for k in FIELD_NAMES),'unexpected native PC2 types'
    assert m.height>=1 and m.width>=10 and m.row_step>=m.width*m.point_step
    raw=np.asarray(m.data,dtype=np.uint8)
    assert len(raw)==m.row_step*m.height,'invalid PC2 data length'
    end='>' if m.is_bigendian else '<'
    for k in FIELD_NAMES:assert 0<=fs[k].offset<=m.point_step-np.dtype(EXPECTED[k][1]).itemsize
    dtype=np.dtype(dict(names=FIELD_NAMES,formats=[end+EXPECTED[k][1] for k in FIELD_NAMES],offsets=[int(fs[k].offset) for k in FIELD_NAMES],itemsize=int(m.point_step)))
    a=np.ndarray((int(m.height),int(m.width)),dtype=dtype,buffer=raw,strides=(int(m.row_step),int(m.point_step))).reshape(-1)
    assert np.isfinite(a['time']).all(),'invalid point time'
    return a
def sample(m,t):
    a=arrays(m);v=a['time'].astype(np.float64)
    return dict(header_ns=ns(m.header.stamp),record_ns=int(t),record_minus_header_s=(t-ns(m.header.stamp))*1e-9,
                points=len(a),time_min=float(v.min()),time_max=float(v.max()),time_first=float(v[0]),time_last=float(v[-1]),
                time_quantiles=np.quantile(v,[.01,.25,.5,.75,.99]).tolist(),nonmonotonic=int(np.sum(np.diff(v)<0)),
                ring_values=np.unique(a['ring']).astype(int).tolist(),
                finite_xyz_fraction=float(np.mean(np.isfinite(a['x'])&np.isfinite(a['y'])&np.isfinite(a['z']))))
def classify(samples,imu_lags):
    h=np.array([r['header_ns'] for r in samples],dtype=np.int64)
    period=float(np.median(np.diff(h))*1e-9)
    assert np.all(np.diff(h)>0) and .07<=period<=.13,'not a validated 10Hz point stream'
    raw_lo=np.array([r['time_min'] for r in samples])
    raw_hi=np.array([r['time_max'] for r in samples])
    eligible=[]
    for units,scale in SCALES.items():
        width=(raw_hi-raw_lo)*scale
        if not (0.75*period<=np.median(width)<=1.25*period and np.all((width>=.02)&(width<=.2))):continue
        lo=raw_lo*scale;hi=raw_hi*scale
        if np.all(np.abs(lo)<=.005):eligible.append((units,scale,'positive_start_relative'))
        if np.all(np.abs(hi)<=.005):eligible.append((units,scale,'negative_end_relative'))
    assert len(eligible)==1,f'cannot uniquely identify point time units and sign convention: {eligible}'
    units,scale,sign=eligible[0]
    lo=raw_lo*scale;hi=raw_hi*scale
    offset=float(np.median(imu_lags))
    robust_imu_jitter=float(np.quantile(np.abs(np.array(imu_lags)-offset),.95))
    assert robust_imu_jitter<=.020,'IMU/bag clock relationship not stable enough to infer LiDAR header anchor'
    lag=np.array([r['record_minus_header_s'] for r in samples])-offset
    # Raw header interpreted as beginning (positive offsets) or ending
    # (negative offsets OR positive time since acquisition start but header
    # assigned at publication). Test completed-scan causality relative to
    # native IMU/record clock. Do not fit to RTK or reference trajectories.
    lag_start=lag-hi
    lag_end=lag
    def stats(x):return dict(median=float(np.median(x)),p05=float(np.quantile(x,.05)),p95=float(np.quantile(x,.95)))
    diagnostic=dict(scan_period_s=period,point_time_unit=units,scale_to_seconds=scale,raw_time_sign=sign,
                    imu_record_minus_header_median_s=offset,imu_clock_jitter_p95_s=robust_imu_jitter,
                    recorded_header_lag=stats(lag),scan_end_lag_start_header=stats(lag_start),scan_end_lag_end_header=stats(lag_end))
    # A completed LiDAR scan normally precedes its bag arrival. A header-start
    # interpretation implying samples arrive ~one frame in the future is
    # rejected when the native IMU/record clock check is stable.
    jitter=max(.006,robust_imu_jitter)
    causal_start=np.quantile(lag_start,.05)>=-jitter and -jitter<=np.median(lag_start)<=.04
    causal_end=np.quantile(lag_end,.05)>=-jitter and -jitter<=np.median(lag_end)<=.04
    if sign=='negative_end_relative':
        anchor='end' if causal_end else None
    elif causal_end and np.median(lag_start)<-max(.02,3*jitter):
        anchor='end'
    elif causal_start and not causal_end:
        anchor='start'
    else:
        anchor=None
    diagnostic['header_anchor']=anchor
    diagnostic['header_anchor_method']='scan period, point time range/sign, completed-scan causality and native IMU/record clock; no GT/RTK fitting'
    return diagnostic

def choose(reader,E,duration):
    inventory=[dict(topic=c.topic,type=c.msgtype,count=c.msgcount,definition=c.msgdef.data) for c in reader.connections]
    (E/'raw_topic_inventory.json').write_text(json.dumps(inventory,indent=2))
    print('Raw topic inventory:',json.dumps([{k:v for k,v in r.items() if k!='definition'} for r in inventory]),flush=True)
    picked=[c for c in reader.connections if c.topic=='/livox/pointcloud2' and c.msgtype==PC2 and c.msgcount>0]
    expected=sum(c.msgcount for c in picked)
    assert picked and 8<=expected/duration<=12,'observed Campus03 LiDAR source no longer valid'
    imu=[c for c in reader.connections if c.topic=='/livox/imu' and c.msgcount>0 and c.msgtype=='sensor_msgs/msg/Imu']
    lags=[]
    for c,t,raw in reader.messages(connections=imu,start=reader.start_time,stop=reader.start_time+4*10**9):
        m=reader.deserialize(raw,c.msgtype);lags.append((t-ns(m.header.stamp))*1e-9)
    assert len(lags)>=200,'insufficient IMU clock evidence'
    samples=[]
    for c,t,raw in reader.messages(connections=picked,start=reader.start_time,stop=reader.start_time+4*10**9):
        m=reader.deserialize(raw,c.msgtype)
        samples.append(sample(m,t))
        (E/'lidar_schema_samples.json').write_text(json.dumps(samples,indent=2))
        if len(samples)>=32:break
    assert len(samples)>=20,'insufficient actual LiDAR timing samples'
    print('Raw point time samples:',json.dumps(samples[:5]),flush=True)
    diagnostic=classify(samples,lags)
    (E/'lidar_time_convention.json').write_text(json.dumps(diagnostic,indent=2))
    print('PointCloud2 timing audit:',json.dumps(diagnostic),flush=True)
    assert diagnostic['header_anchor'] is not None,'LiDAR header anchor ambiguous; no deskew input guessed'
    mapping=dict(source_topic='/livox/pointcloud2',source_type=PC2,source_connections=len(picked),source_count=expected,
        rate_per_bag_second=expected/duration,target_topic='/rtk/livox_lidar',target_type=PC2,
        super_lio_lidar_type=3,decoder='native generic XYZIT (VELO16 field parser); physical sensor MID-360; ring retained, tag unavailable',
        **diagnostic)
    (E/'lidar_mapping.json').write_text(json.dumps(mapping,indent=2))
    return picked,mapping

# canonical PC2 packed layout, matching observed source. Keep ring as recorded
# even though pinned Super-LIO's XYZIT decoder does not consume it.
OUT=np.dtype(dict(names=FIELD_NAMES,formats=['<f4']*5+['<u2'],offsets=[0,4,8,12,16,20],itemsize=22))
def normalize(m,T,mapping,stats,record_ns):
    a=arrays(m);v=a['time'].astype(np.float64)*mapping['scale_to_seconds'];lo=float(v.min());hi=float(v.max())
    assert .02<=hi-lo<=.2,'point time span changed'
    if mapping['raw_time_sign']=='positive_start_relative':assert abs(lo)<=.005,'relative time base changed'
    else:assert abs(hi)<=.005,'relative time base changed'
    # Retain recorded acquisition times under the selected frame anchor.
    h=ns(m.header.stamp)
    if mapping['header_anchor']=='end':
        first_ns=h+int(round((lo-hi)*1e9))
        relative=v-lo
    else:
        # Keep raw header as frame start where offsets are nonnegative.
        # For a tiny negative first offset, move start time by that amount.
        shift=min(lo,0.);first_ns=h+int(round(shift*1e9));relative=v-shift
    assert relative.min()>=-1e-10 and relative.max()<=.205
    order=None
    if np.any(np.diff(relative)<0):
        order=np.argsort(relative,kind='stable');stats['sorted_frames']+=1
    if stats.get('last_header_ns') is not None:assert first_ns>stats['last_header_ns'],'corrected scan headers nonmonotonic'
    stats['last_header_ns']=first_ns
    stats['max_scan_span_s']=max(stats.get('max_scan_span_s',0.),hi-lo)
    stats['frames']+=1
    stats.setdefault('scan_end_lags_s',[]).append((int(record_ns)-first_ns)*1e-9-float(relative.max())-mapping['imu_record_minus_header_median_s'])
    # No fabricated per-point intensity, ring, or tag; stable sorting only when needed.
    packed=np.empty(len(a),dtype=OUT)
    for k in FIELD_NAMES:
        values=relative if k=='time' else a[k]
        packed[k]=values if order is None else values[order]
    stamp=T['builtin_interfaces/msg/Time'](first_ns//10**9,first_ns%10**9)
    header=T['std_msgs/msg/Header'](stamp,str(m.header.frame_id))
    fields=[T['sensor_msgs/msg/PointField'](k,i,EXPECTED[k][0],1) for k,i in zip(FIELD_NAMES,[0,4,8,12,16,20])]
    return T[PC2](header,1,len(packed),fields,False,22,len(packed)*22,packed.view(np.uint8),bool(m.is_dense))
