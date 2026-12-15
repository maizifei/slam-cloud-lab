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
    picked=[c for c in reader.connections if c.topic=='/livox/pointcloud2' and c.msgtype==PC2 and c.msgcount>0]
    imu=[c for c in reader.connections if c.topic=='/livox/imu' and c.msgcount>0 and c.msgtype=='sensor_msgs/msg/Imu']
    gnss=[c for c in reader.connections if c.topic=='/byh_uav/ZEDF9P' and c.msgcount>0]
    expected=sum(c.msgcount for c in picked)
    assert picked and imu and 8<=expected/duration<=12
    # Inspect the entire native stream, not just startup. Record time is ONLY
    # evidence about delivery latency; it is never substituted for sensor time.
    L=[];I=[];G=[];samples=[];ids={c.id for c in picked};iids={c.id for c in imu}
    for c,t,raw in reader.messages(connections=picked+imu+gnss):
        m=reader.deserialize(raw,c.msgtype);h=ns(m.header.stamp)
        if c.id in ids:
            a=arrays(m);v=a['time'].astype(np.float64)
            L.append([h,t,float(v.min()),float(v.max()),len(a)])
            if len(samples)<32:samples.append(sample(m,t))
        elif c.id in iids:I.append([h,t])
        else:G.append([h,t])
    (E/'lidar_schema_samples.json').write_text(json.dumps(samples,indent=2))
    assert len(L)==expected and len(I)>=100*duration and len(samples)>=20
    L=np.array(L,dtype=np.float64);I=np.array(I,dtype=np.int64);G=np.array(G,dtype=np.int64)
    # Preserve exact epoch nanoseconds in the source lists by subtracting
    # near-origin times for arithmetic; float64 absolute ns rounding <256ns.
    h=L[:,0];r=L[:,1];span_raw=L[:,3]-L[:,2]
    period=float(np.median(np.diff(h))*1e-9)
    t0=reader.start_time
    np.savetxt(E/'raw_lidar_clock.csv',np.column_stack([(r-t0)*1e-9,(h-t0)*1e-9,L[:,2:]]),delimiter=',',header='record_s,header_s,raw_time_min,raw_time_max,points',comments='')
    np.savetxt(E/'imu_clock_timeline.csv',np.column_stack([(I[:,1]-t0)*1e-9,(I[:,0]-t0)*1e-9,(I[:,1]-I[:,0])*1e-9]),delimiter=',',header='record_s,header_s,record_minus_header_s',comments='')
    if len(G):np.savetxt(E/'gnss_clock_timeline.csv',np.column_stack([(G[:,1]-t0)*1e-9,(G[:,0]-t0)*1e-9,(G[:,1]-G[:,0])*1e-9]),delimiter=',',header='record_s,header_s,record_minus_header_s',comments='')
    assert np.all(np.diff(h)>0) and .07<=period<=.13,'LiDAR frame timing invalid'
    assert np.all(np.diff(I[:,0])>0),'IMU header timestamps nonmonotonic'
    eligible=[]
    for unit,scale in SCALES.items():
        width=span_raw*scale;lo=L[:,2]*scale;hi=L[:,3]*scale
        if not (.75*period<=np.median(width)<=1.25*period and np.all((width>=.02)&(width<=.2))):continue
        if np.all(np.abs(lo)<=.005):eligible.append((unit,scale,'positive_start_relative'))
        if np.all(np.abs(hi)<=.005):eligible.append((unit,scale,'negative_end_relative'))
    assert len(eligible)==1,f'point time unit/sign ambiguous: {eligible}'
    unit,scale,sign=eligible[0];lo=L[:,2]*scale;hi=L[:,3]*scale
    ilags=(I[:,1]-I[:,0])*1e-9
    ir=I[:,1];assert np.all(np.diff(ir)>=0)
    local=[];jitter=[]
    for t in r:
        i,j=np.searchsorted(ir,[t-500e6,t+500e6])
        x=ilags[i:j];assert len(x)>=20,'missing local IMU delivery clock evidence'
        m=float(np.median(x));local.append(m);jitter.append(float(np.quantile(np.abs(x-m),.95)))
    local=np.array(local);jitter=np.array(jitter)
    raw_lag=(r-h)*1e-9
    start_lag=raw_lag-local-hi
    end_lag=raw_lag-local
    def q(v):
        return dict(median=float(np.median(v)),p05=float(np.quantile(v,.05)),p95=float(np.quantile(v,.95)))
    t0=reader.start_time;elapsed=(r-t0)*1e-9
    windows=[]
    for k in sorted(set((elapsed//10).astype(int))):
        mask=(elapsed//10).astype(int)==k
        if np.sum(mask)<20:continue
        ms=float(np.median(start_lag[mask]));me=float(np.median(end_lag[mask]));jj=float(np.median(jitter[mask]))
        vote='start' if -.025<=ms<=.06 and me>=.075 and jj<=.03 else 'end' if -.025<=me<=.05 and ms<=-.04 and jj<=.03 else 'inconclusive'
        windows.append(dict(t0_s=int(k)*10,n=int(mask.sum()),imu_lag=q(local[mask]),lidar_lag=q(raw_lag[mask]),start_end_lag=q(start_lag[mask]),end_end_lag=q(end_lag[mask]),local_imu_jitter_median_s=jj,vote=vote))
    votes={k:sum(x['vote']==k for x in windows) for k in ('start','end','inconclusive')}
    diag=dict(point_time_unit=unit,scale_to_seconds=scale,raw_time_sign=sign,scan_period_s=period,imu_record_minus_header=q(ilags),lidar_record_minus_header=q(raw_lag),local_imu_lag=q(local),start_end_lag=q(start_lag),end_end_lag=q(end_lag),votes=votes,windows=windows)
    if len(G):diag['gnss_record_minus_header']=q((G[:,1]-G[:,0])*1e-9)
    # Anchor inference uses differential local delivery latency, not a
    # startup offset and never the truth. Positive excess lag alone may
    # reflect buffering; a contradictory confident window prevents replay.
    anchor=None
    if sign=='negative_end_relative':
        if votes['end']>=3 and votes['start']==0:anchor='end'
    elif votes['start']>=3 and votes['end']==0:anchor='start'
    elif votes['end']>=3 and votes['start']==0:anchor='end'
    diag['header_anchor']=anchor
    np.savetxt(E/'scan_clock_timeline.csv',np.column_stack([elapsed,(h-t0)*1e-9,lo,hi,raw_lag,local,jitter,start_lag,end_lag]),delimiter=',',header='record_s,header_s,point_lo_s,point_hi_s,lidar_record_lag_s,local_imu_record_lag_s,imu_lag_jitter_s,start_end_record_lag_s,end_end_record_lag_s',comments='')
    np.savetxt(E/'imu_clock_timeline.csv',np.column_stack([(I[:,1]-t0)*1e-9,(I[:,0]-t0)*1e-9,ilags]),delimiter=',',header='record_s,header_s,record_minus_header_s',comments='')
    (E/'lidar_time_convention.json').write_text(json.dumps(diag,indent=2))
    print('Full-sequence clock audit:',json.dumps({k:v for k,v in diag.items() if k!='windows'}),flush=True)
    print('Clock-window votes:',json.dumps([dict(t0_s=x['t0_s'],vote=x['vote'],imu_lag=x['imu_lag']['median'],start=x['start_end_lag']['median'],end=x['end_end_lag']['median']) for x in windows]),flush=True)
    assert anchor is not None,'conflicting or insufficient local clock evidence; no replay'
    # Validate physical sensor-time overlap and IMU brackets. The last scan
    # may end after the final IMU sample; this is counted, not extrapolated.
    ends=h+(hi*1e9 if anchor=='start' else 0)
    idx=np.searchsorted(I[:,0],ends,side='left');valid=(idx>0)&(idx<len(I));gap=np.full(len(ends),np.inf)
    gap[valid]=(I[idx[valid],0]-I[idx[valid]-1,0])*1e-9
    bracket=float(np.mean(gap<=.025))
    chosen_lag=start_lag if anchor=='start' else end_lag
    diag.update(imu_bracket_fraction=bracket,imu_header_period_s=q(np.diff(I[:,0])*1e-9),chosen_end_record_lag=q(chosen_lag),negative_lag_fraction=float(np.mean(chosen_lag<-.03)))
    (E/'lidar_time_convention.json').write_text(json.dumps(diag,indent=2))
    print('Physical-time gate:',json.dumps({k:diag[k] for k in ['imu_bracket_fraction','imu_header_period_s','chosen_end_record_lag','negative_lag_fraction']}),flush=True)
    assert bracket>=.98 and diag['negative_lag_fraction']<=.05,'physical-time overlap / scan causality gate failed'
    mapping=dict(source_topic='/livox/pointcloud2',source_type=PC2,source_connections=len(picked),source_count=expected,
        rate_per_bag_second=expected/duration,target_topic='/rtk/livox_lidar',target_type=PC2,
        super_lio_lidar_type=3,decoder='native generic XYZIT; physical MID-360',point_time_unit=unit,scale_to_seconds=scale,
        raw_time_sign=sign,header_anchor=anchor,scan_period_s=period,full_sequence_clock_audit=diag)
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
    stats.setdefault('scan_end_lags_s',[]).append((int(record_ns)-first_ns)*1e-9-float(relative.max()))
    # No fabricated per-point intensity, ring, or tag; stable sorting only when needed.
    packed=np.empty(len(a),dtype=OUT)
    for k in FIELD_NAMES:
        values=relative if k=='time' else a[k]
        packed[k]=values if order is None else values[order]
    stamp=T['builtin_interfaces/msg/Time'](first_ns//10**9,first_ns%10**9)
    header=T['std_msgs/msg/Header'](stamp,str(m.header.frame_id))
    fields=[T['sensor_msgs/msg/PointField'](k,i,EXPECTED[k][0],1) for k,i in zip(FIELD_NAMES,[0,4,8,12,16,20])]
    return T[PC2](header,1,len(packed),fields,False,22,len(packed)*22,packed.view(np.uint8),bool(m.is_dense))
