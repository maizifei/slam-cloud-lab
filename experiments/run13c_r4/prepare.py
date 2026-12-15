"""Create 1 Hz RTK input from official RTKLIB fixes; verify GPST/UTC and never use GT as input."""
import os, pathlib, json, datetime as dt, math, statistics, collections, bisect, shutil
import numpy as np, yaml
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores,get_typestore,get_types_from_msg
from rosbags.rosbag2 import Writer
from sys import path
path.insert(0,'experiments/run13a')
path.insert(0,'experiments/run13c')
from native_pc2 import choose,normalize,PC2
from sidecar import ubx
P=pathlib.Path('msn_data/msn-de-campus/extracted')/os.environ['MSN_SEQUENCE']
E=pathlib.Path('evidence/run13b');E.mkdir(parents=True,exist_ok=True)
def ns(s):return int(s.sec)*10**9+int(s.nanosec)
def utc(row):return dt.datetime(*row['utc'],tzinfo=dt.timezone.utc).timestamp()
def stats(a):
    return dict(n=len(a),min=min(a),median=statistics.median(a),max=max(a)) if a else dict(n=0)
# Verify GPST-UTC via independent UBX iTOW and date; 2025 leap seconds 18.
raw=ubx(next(P.glob('GNSS/raw/*.ubx')))
pvt=[x for x in raw['nav_pvt'] if x['utc_valid']&3==3]
gps0=dt.datetime(1980,1,6,tzinfo=dt.timezone.utc).timestamp()
offsets=[(x['iTOW_ms']/1000-(utc(x)-gps0)%604800+302400)%604800-302400 for x in pvt]
assert offsets and max(abs(x-18) for x in offsets)<.01,'GPS-UTC offset not verified'
from rtk_input import parse
choice=next(x for x in json.load(open('inventory/selection.json')) if x['sequence']==os.environ['MSN_SEQUENCE'])
src=P/'GNSS/raw'/choice['rtk_file']
rtk,rtk_scale=parse(src)
times=[x['t'] for x in rtk]
cfg=yaml.safe_load((P/'config.yaml').read_text().replace('%YAML:1.0',''))
B_L=np.array(cfg['body_T_lidar']).reshape(4,4);R=B_L[:3,:3];t=B_L[:3,3];assert np.linalg.norm(R.T@R-np.eye(3))<.001 and np.linalg.det(R)>.99
# Same MID-360 nominal internal calibration as Run12 (hardware-specific, not fitted to truth).
base=yaml.safe_load(pathlib.Path('config/rtk_slam/experiment.yaml').read_text())
IL=np.array(base['frames']['t_imu_lidar_m']);IR=np.array(base['frames']['r_imu_lidar_row_major']).reshape(3,3)
base['frames']['t_imu_antenna_m']=(IL+IR@R.T@(np.array(cfg['antlever'])-t)).tolist()
base['frames']['t_imu_base_m']=(IL+IR@R.T@(-t)).tolist()
base['sequence']='msn_campus_'+os.environ['MSN_SEQUENCE'];base['gnss']['rate_hz']=1.0;base['gnss']['accepted_quality_codes']=[1]
pathlib.Path('config/rtk_slam/experiment.yaml').write_text(yaml.safe_dump(base))
(E/'dataset_config.yaml').write_text(yaml.safe_dump(base))
# Inspect truth file independently; do not fit or feed it into conversion.
gt=np.loadtxt(P/'GroundTruth.TXT'); assert gt.ndim==2 and gt.shape[1]==8
bag=next(P.glob('*.bag'));store=get_typestore(Stores.ROS2_JAZZY)
store.register(get_types_from_msg("uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line","livox_ros_driver2/msg/CustomPoint"))
store.register(get_types_from_msg("std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points","livox_ros_driver2/msg/CustomMsg"))
T=store.types
def header(h):return T['std_msgs/msg/Header'](T['builtin_interfaces/msg/Time'](int(h.stamp.sec),int(h.stamp.nanosec)),str(h.frame_id))
def vec(v,scale=1.):return T['geometry_msgs/msg/Vector3'](float(v.x)*scale,float(v.y)*scale,float(v.z)*scale)
with AnyReader([bag],default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
    start=reader.start_time;end=reader.end_time
    # Whole sequence GNSS quality and ground truth time coverage.
    overlap=[r for r in rtk if start/1e9<=r['t']<=end/1e9]
    gpts0=start/1e9-gps0+18;week=math.floor(gpts0/604800)
    gt_utc=gt[:,0]+gps0+week*604800-18
    gt_audit=dict(rows=len(gt),first_sow=float(gt[0,0]),last_sow=float(gt[-1,0]),overlap_rows=int(np.sum((gt_utc>=start/1e9)&(gt_utc<=end/1e9))),quaternion_norm_error_max=float(np.max(abs(np.linalg.norm(gt[:,4:],axis=1)-1))),monotonic=bool(np.all(np.diff(gt[:,0])>0)),frame_verified=False)
    fixed=[r for r in overlap if r['q']==1 and r['cov_valid']]
    # Full recording, no GT used for input selection.
    span=lambda rr: math.hypot((max(x['lat'] for x in rr)-min(x['lat'] for x in rr))*111000,(max(x['lon'] for x in rr)-min(x['lon'] for x in rr))*95000) if rr else 0
    duration=(end-start)/1e9
    stop=end
    summary=dict(source=str(bag),bag_start_utc=start/1e9,bag_end_utc=end/1e9,gpst_utc_offset_s=18,rtk_time_scale=rtk_scale,rtk_file=str(src),rtk_q_all=dict(collections.Counter(r['q'] for r in rtk)),rtk_q_bag=dict(collections.Counter(r['q'] for r in overlap)),fixed_cov_valid=len(fixed),fixed_span_m=span(fixed),full_duration_s=duration,gt=gt_audit,antenna_in_imu=base['frames']['t_imu_antenna_m'],base_in_imu=base['frames']['t_imu_base_m'],rtk_input_provenance='published RTKLIB result; causal processing method unverified')
    (E/'input_audit.json').write_text(json.dumps(summary,indent=2))
    assert len(fixed)>=20 and span(fixed)>=10,'insufficient actual Fixed positions'
    lidar_inputs,mapping=choose(reader,E,duration)
    lidar_ids={c.id for c in lidar_inputs}
    selected=[c for c in reader.connections if c.topic in ['/livox/imu','/byh_uav/ZEDF9P'] and c.msgcount>0]+lidar_inputs
    summary['lidar_mapping']=mapping
    # Switch only the recorded message decoder. Keep every physical sensor
    # calibration, filter and estimator parameter equal to the frozen R0.
    lio_path=pathlib.Path('config/rtk_slam/super_lio.yaml')
    before=yaml.safe_load(lio_path.read_text())
    import copy
    after=copy.deepcopy(before)
    params=after['/**']['ros__parameters']
    assert params['lio.sensor.lidar_type']==1 and params['lio.ros.lidar_topic']=='/rtk/livox_lidar'
    params['lio.sensor.lidar_type']=mapping['super_lio_lidar_type']
    assert params['lio.sensor.lidar_type']==3
    lio_path.write_text(yaml.safe_dump(after))
    (E/'super_lio_input_config.yaml').write_text(yaml.safe_dump(after))
    (E/'super_lio_input_delta.json').write_text(json.dumps({'lio.sensor.lidar_type':{'before':1,'after':3},'reason':'generic XYZIT PointCloud2 parser for recorded MID-360 data'},indent=2))
    summary['raw_counts_by_topic']={c.topic:sum(x.msgcount for x in selected if x.topic==c.topic) for c in selected}
    (E/'input_audit.json').write_text(json.dumps(summary,indent=2))
    assert any(c.topic=='/livox/imu' and c.msgtype=='sensor_msgs/msg/Imu' for c in selected),'missing native MID-360 IMU'
    assert any(c.topic=='/byh_uav/ZEDF9P' for c in selected),'missing raw GNSS timing messages'
    startup=[]
    for c,t,rawdata in reader.messages(connections=[c for c in selected if c.topic=='/livox/imu'],start=start,stop=start+10**9):
        m=reader.deserialize(rawdata,c.msgtype);startup.append([math.sqrt(m.linear_acceleration.x**2+m.linear_acceleration.y**2+m.linear_acceleration.z**2),math.sqrt(m.angular_velocity.x**2+m.angular_velocity.y**2+m.angular_velocity.z**2)])
    med=statistics.median(x[0] for x in startup);sd=statistics.pstdev(x[0] for x in startup)*9.80665;gyro=statistics.median(x[1] for x in startup)
    summary['startup_imu']={'n':len(startup),'acc_norm_g':med,'acc_std_si':sd,'gyro_median':gyro}
    (E/'input_audit.json').write_text(json.dumps(summary,indent=2))
    assert len(startup)>100 and .7<med<1.3 and sd<.3 and gyro<.1,'startup IMU unit/stillness not verified'
    counts=collections.Counter();raw_counts=collections.Counter();matches=[];used=set();pc2_stats={'frames':0,'sorted_frames':0}
    with Writer(pathlib.Path('data/msn_converted'),version=9) as w:
        imu=w.add_connection('/livox/imu','sensor_msgs/msg/Imu',typestore=store);lidar=w.add_connection('/rtk/livox_lidar',PC2,typestore=store);fix=w.add_connection('/rtk/fixed','sensor_msgs/msg/NavSatFix',typestore=store)
        for c,t,rawdata in reader.messages(connections=selected,start=start,stop=stop):
            m=reader.deserialize(rawdata,c.msgtype);h=header(m.header);stamp=ns(m.header.stamp)
            if c.topic=='/livox/imu':
                q=m.orientation
                typ='sensor_msgs/msg/Imu'
                msg=T[typ](h,T['geometry_msgs/msg/Quaternion'](q.x,q.y,q.z,q.w),np.array(m.orientation_covariance,dtype=np.float64),vec(m.angular_velocity),np.array(m.angular_velocity_covariance,dtype=np.float64),vec(m.linear_acceleration,9.80665),np.array(m.linear_acceleration_covariance,dtype=np.float64)*9.80665**2)
                conn=imu
            elif c.id in lidar_ids:
                typ=PC2
                msg=normalize(m,T,mapping,pc2_stats,t)
                conn=lidar
            else:
                j=bisect.bisect_left(times,stamp/1e9);k=min((k for k in (j-1,j) if 0<=k<len(times)),key=lambda k:abs(times[k]-stamp/1e9));r=rtk[k];delta=stamp/1e9-r['t']
                matches.append(dict(bag_stamp=stamp/1e9,rtk_utc=r['t'],dt=delta,q=r['q'],cov_valid=r['cov_valid']))
                if not (0<=delta<=.25 and k not in used and r['q']==1 and r['cov_valid']):continue
                used.add(k);tn=int(round(r['t']*1e9));h.stamp=T['builtin_interfaces/msg/Time'](tn//10**9,tn%10**9);h.frame_id='gnss_antenna'
                typ='sensor_msgs/msg/NavSatFix';msg=T[typ](h,T['sensor_msgs/msg/NavSatStatus'](2,1),r['lat'],r['lon'],r['h'],np.array(r['cov'],dtype=np.float64).reshape(-1),3);conn=fix
            w.write(conn,t,store.serialize_cdr(msg,typ));raw_counts[c.topic]+=1;counts['/livox/lidar' if c.id in lidar_ids else c.topic]+=1
            if counts.total()%10000==0:assert shutil.disk_usage('.').free>12*1024**3
    (E/'rtk_matches.json').write_text(json.dumps(matches,indent=2))
    delays=np.array(pc2_stats.pop('scan_end_lags_s',[]))
    assert len(delays)==pc2_stats['frames'] and len(delays)>0
    pc2_stats['raw_scan_end_record_lag_s']=dict(median=float(np.median(delays)),p05=float(np.quantile(delays,.05)),p95=float(np.quantile(delays,.95)))
    (E/'native_pc2_conversion_stats.json').write_text(json.dumps(pc2_stats,indent=2))
    summary['native_pc2_conversion_stats']=pc2_stats
    summary['written']=dict(counts);summary['written_by_source_topic']=dict(raw_counts);summary['matched_dt_s']=stats([x['dt'] for x in matches if 0<=x['dt']<=.25]);summary['match_fraction']=sum(0<=x['dt']<=.25 for x in matches)/max(1,len(matches))
    (E/'input_audit.json').write_text(json.dumps(summary,indent=2))
    # Campus may have missing raw RTK solutions; do not reject genuine outages
    # simply because not all GNSS messages have a matching RTKLIB timestamp.
    summary['fixed_input_coverage']=counts['/byh_uav/ZEDF9P']/max(1,len(fixed))
    (E/'input_audit.json').write_text(json.dumps(summary,indent=2))
    # Fail before transferring to playback; never accept a ROS2 bag with
    # missing, empty, or substantially truncated LiDAR data.
    expected=mapping['source_count'];actual=counts['/livox/lidar']
    assert actual>=100 and actual>=.998*expected and actual/duration>=8,'LiDAR conversion coverage gate failed'
    # Full-sequence local-clock and physical IMU bracket gates were verified
    # before conversion. Delays here are raw delivery telemetry, not sensor offsets.
    assert pc2_stats['frames']==mapping['source_count'],'converted PC2 frame count mismatch'
    assert counts['/livox/imu']>=100*duration,'IMU conversion coverage gate failed'
    assert counts['/byh_uav/ZEDF9P']>=100 and summary['fixed_input_coverage']>=.90,'available Fixed epochs could not be matched causally'
print(summary)

