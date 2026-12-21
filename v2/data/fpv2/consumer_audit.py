"""C3-B-A: full candidate point-time and frozen Super-LIO consumer audit.

No sensor mutation, no GNSS, no estimator, no GT. Both header hypotheses remain
conditional until source clock provenance and real replay validate them.
"""
import argparse,hashlib,json,math,sqlite3,subprocess
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
TOP='/os_cloud_node/points'
IMUS=('/os_cloud_node/imu/data_raw','/stim300/imu/data_raw','/3dm_ins/imu/data_raw')
COUNTS={TOP:800,IMUS[0]:7999,IMUS[1]:16000,IMUS[2]:39264}
FIELDS={'x':(0,7),'y':(4,7),'z':(8,7),'intensity':(16,7),'t':(20,6),'range':(32,6)}
def need(ok,msg):
    if not ok:raise ValueError(msg)
def read(p):return json.loads(Path(p).read_text())
def write(p,v):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(v,indent=2,sort_keys=True,allow_nan=False)+'\n')
def digest(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def stats(v):
    a=np.asarray(v,dtype=np.float64)
    if not len(a):return None
    need(np.all(np.isfinite(a)),'nonfinite summary')
    return dict(min=float(a.min()),median=float(np.median(a)),p95=float(np.percentile(a,95)),max=float(a.max()),mean=float(a.mean()))
def stamp(m):
    h=m.header.stamp;need(0<=h.nanosec<10**9,'invalid header');return h.sec*10**9+h.nanosec
def source_contract(root,r):
    sha=subprocess.check_output(['git','-c','safe.directory='+str(root.resolve()),'-C',str(root),'rev-parse','HEAD'],text=True).strip()
    need(sha==r['super_lio_revision'],'algorithm revision changed')
    paths=['src/super_lio/src/ros/ROSWrapper.cpp','src/super_lio/src/lio/super_lio.cpp','src/basic/include/basic/alias.h','src/super_lio/config/NTU.yaml']
    src,lio,alias,cfg=[(root/p).read_text() for p in paths]
    case=src.split('case OUSTER:',1)[1].split('default:',1)[0]
    for token in ['pcl::fromROSMsg(*msg, pl_orig)','lidar_data.start_time = stampToSec(msg->header.stamp)','i += g_filter_rate','validPoint(pt.x, pt.y, pt.z)','offset_time = pt.t * 1e-9','lidar_data.end_time = lidar_data.start_time + offset_time']:
        need(token in case,'consumer Ouster branch changed')
    need('point_imu = TLI_R * raw + TLI_t' in lio and 'const double time = start_time + point.offset_time' in lio,'consumer time/extrinsic contract changed')
    need('last_timestamp_imu_ < meas.lidar.end_time' in src,'consumer IMU synchronization changed')
    need(all(x in alias for x in ['(float, x, x)','(float, y, y)','(float, z, z)','(float, intensity, intensity)','(std::uint32_t, t, t)','(std::uint32_t, range, range)']),'consumer registered point fields changed')
    import yaml
    p=yaml.safe_load(cfg)['/**']['ros__parameters']
    need((p['lio.sensor.lidar_type'],p['lio.sensor.filter_rate'],p['lio.sensor.blind'],p['lio.sensor.maxrange'])==(r['lidar_type'],r['filter_rate'],r['blind_m'],r['max_range_m']),'NTU baseline changed')
    return dict(revision=sha,source_sha256={p:digest(root/p) for p in paths},point_fields=FIELDS,consumer_frame_end='last accepted point, not maximum',consumer_time_origin='header.stamp plus t*1e-9',extrinsic_use='p_I=R_I_L*p_L+t_I_L',imu_sync='wait for last IMU >= declared lidar end',consumer_config_subset=dict(lidar_type=7,filter_rate=3,blind_m=2.,max_range_m=150.))
def calibration(cal):
    tf=cal['ouster_static_tf'];raw=cal['official_sensor_calibration']['ouster00.yaml']
    need(tf['parent']=='ouster00' and tf['child']=='ouster00_imu' and tf['quaternion_xyzw']==[0,0,0,1],'unexpected TF')
    t=tf['translation_m'];need(t==raw['translation_sensor_ouster00_imu']['data'] and raw['quaternion_sensor_ouster00_imu']['data']==[1,0,0,0],'calibration disagreement')
    return dict(official_T_L_I_translation_m=t,consumer_T_I_L_translation_m=[-x for x in t],consumer_T_I_L_rotation_row_major=[1.,0.,0.,0.,1.,0.,0.,0.,1.],official_timeshift_s=raw['timeshift_sensor_ouster00_imu'],scope='static identity-rotation TF inverse; candidate only, not trajectory validated')
def frame(m,r):
    need((m.width,m.height,m.point_step,m.row_step,m.is_bigendian)==(1024,128,48,49152,False) and len(m.data)==m.row_step*m.height,'unexpected cloud layout')
    f={x.name:(x.offset,x.datatype,x.count) for x in m.fields}
    need(all(f[k]==(*v,1) for k,v in FIELDS.items()),'PCL field mapping differs')
    dtype=np.dtype(dict(names=list(FIELDS),formats=['<f4','<f4','<f4','<f4','<u4','<u4'],offsets=[x[0] for x in FIELDS.values()],itemsize=m.point_step))
    a=np.ndarray((m.height,m.width),dtype=dtype,buffer=memoryview(m.data),strides=(m.row_step,m.point_step)).reshape(-1)
    raw_max=int(a['t'].max());raw_min=int(a['t'].min());raw_count=len(a)
    a=a[::r['filter_rate']]
    x=a['x'].astype(np.float64);y=a['y'].astype(np.float64);z=a['z'].astype(np.float64)
    d=x*x+y*y+z*z;v=np.isfinite(x)&np.isfinite(y)&np.isfinite(z)&(d>r['blind_m']**2)&(d<r['max_range_m']**2)
    ts=a['t'][v].astype(np.int64)
    need(len(ts)>0,'empty accepted point scan')
    return dict(raw_points=int(raw_count),raw_min=raw_min,raw_max=raw_max,implausible=int(np.sum(ts>200_000_000)),n=int(len(ts)),min=int(ts.min()),max=int(ts.max()),last=int(ts[-1]),backwards=int(np.sum(np.diff(ts)<0)),later_than_last=int(np.sum(ts>ts[-1])),zero=int(np.sum(ts==0)))
def coverage(imu,starts,ends):
    x=np.asarray(imu,dtype=np.int64);a=np.asarray(starts,dtype=np.int64);b=np.asarray(ends,dtype=np.int64)
    before=np.searchsorted(x,a,side='right')-1;after=np.searchsorted(x,b,side='left')
    good=(before>=0)&(after<len(x))
    return dict(bracketed_frames=int(good.sum()),unbracketed_frames=int((~good).sum()),start_preceding_gap_ns=stats(a[good]-x[before[good]]),end_following_gap_ns=stats(x[after[good]]-b[good]))
def audit(view,normalization,root,r,out):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2,Imu
    q=read(normalization/'qualification.json');conv=read(normalization/'conversion.json')
    need(q['normalization_pass'] and q['reference_isolation_pass'] and q['contract_key']==r['candidate_contract_key'] and q['counts']==COUNTS and conv['semantic_readback_equal'] and conv['source_ordered_sha256']==conv['readback_ordered_sha256']==r['candidate_ordered_sha256'],'C3-A repeatability gate')
    manifest=read(view/'input-manifest.json')
    need(manifest['contract_key']==r['candidate_contract_key'] and set(manifest['topic_inventory'])==set(COUNTS),'candidate view mismatch')
    need(set(x.name for x in view.iterdir())=={'sensors','calibration.json','input-manifest.json'},'unexpected consumer view')
    for name,h in manifest['files'].items():need(digest(view/name)==h,'candidate input byte mismatch')
    contract=source_contract(root,r);cal=calibration(read(view/'calibration.json'))
    dbs=list((view/'sensors').glob('*.db3'));need(len(dbs)==1,'single candidate db expected')
    rows=[];imus={k:[] for k in IMUS};acc={k:[] for k in IMUS};gyro={k:[] for k in IMUS};frames={}
    with sqlite3.connect(dbs[0].resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        for n,t,b in con.execute('select topics.name,messages.timestamp,messages.data from messages join topics on messages.topic_id=topics.id order by messages.id'):
            if n==TOP:
                m=deserialize_message(b,PointCloud2);h=stamp(m);a=frame(m,r);a.update(header=h,record=t);rows.append(a);frames.setdefault(n,set()).add(m.header.frame_id)
            else:
                need(n in imus,'unexpected topic');m=deserialize_message(b,Imu);imus[n].append(stamp(m));frames.setdefault(n,set()).add(m.header.frame_id)
                av=m.linear_acceleration;gv=m.angular_velocity
                acc[n].append(math.sqrt(av.x**2+av.y**2+av.z**2));gyro[n].append(math.sqrt(gv.x**2+gv.y**2+gv.z**2))
    need(len(rows)==COUNTS[TOP] and all(len(imus[k])==COUNTS[k] for k in IMUS),'message count mismatch')
    headers=np.array([x['header'] for x in rows],dtype=np.int64);record=np.array([x['record'] for x in rows],dtype=np.int64)
    need(np.all(np.diff(headers)>0) and all(np.all(np.diff(v)>0) for v in imus.values()),'nonmonotonic headers')
    maximum=np.array([x['max'] for x in rows]);minimum=np.array([x['min'] for x in rows]);last=np.array([x['last'] for x in rows])
    later=maximum-last
    timing=dict(raw_points=sum(x['raw_points'] for x in rows),raw_max_t_ns=stats([x['raw_max'] for x in rows]),raw_min_t_ns=stats([x['raw_min'] for x in rows]),accepted_points_over_200ms=sum(x['implausible'] for x in rows),accepted_points=sum(x['n'] for x in rows),frames=len(rows),frames_with_nonmonotonic_accepted_t=sum(x['backwards']>0 for x in rows),frames_last_not_max=int(np.sum(later>0)),points_after_consumer_end=sum(x['later_than_last'] for x in rows),last_to_max_ns=stats(later),max_t_ns=stats(maximum),min_t_ns=stats(minimum),valid_point_count=stats([x['n'] for x in rows]),header_gap_ns=stats(np.diff(headers)),record_minus_header_ns=stats(record-headers),header_plus_max_record_lag_ns=stats(record-headers-maximum),header_as_scan_end_record_lag_ns=stats(record-headers),next_header_minus_header_plus_max_ns=stats(headers[1:]-headers[:-1]-maximum[:-1]))
    hypotheses={'header_is_scan_start':(headers+minimum,headers+maximum),'header_is_scan_end':(headers+minimum-maximum,headers)}
    sensor={}
    for k,v in imus.items():
        initial=np.asarray(v)<v[0]+10**9
        sensor[k]=dict(count=len(v),gap_ns=stats(np.diff(v)),first_second_acc_norm_m_s2=stats(np.asarray(acc[k])[initial]),first_second_gyro_norm_rad_s=stats(np.asarray(gyro[k])[initial]),bracket_coverage={key:coverage(v,*pair) for key,pair in hypotheses.items()})
    # This is a diagnostic gate. A successful run may find the unmodified consumer incompatible.
    result=dict(experiment_id=r['experiment_id'],diagnostic_pass=True,candidate_readback_repeatability=True,contract=contract,calibration=cal,frame_ids={n:sorted(v) for n,v in frames.items()},point_time=timing,imu=sensor,header_origin_confirmed=False,header_hypotheses_scope='record and IMU bracketing diagnostics; no common-clock proof',unmodified_last_end_pass=bool(np.all(later==0) and all(x['implausible']==0 for x in rows)),algorithm_replay_qualified=False,algorithm_run=False,promotion=False)
    write(out/'bag_audit.json',result)
    write(out/'qualification.json',dict(experiment_id=r['experiment_id'],diagnostic_pass=True,candidate_readback_repeatability=True,unmodified_last_end_pass=result['unmodified_last_end_pass'],header_origin_confirmed=False,algorithm_run=False,promotion=False))
def main():
    p=argparse.ArgumentParser();p.add_argument('--request',type=Path,default=HERE/'c3b-request.json');p.add_argument('--view',type=Path,required=True);p.add_argument('--normalization',type=Path,required=True);p.add_argument('--source',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
    r=read(a.request);need(r['experiment_id']=='V2-P1-06-C3-B-A' and r['source_run']==50719845532 and r['source_artifact']==17403877398 and r['promotion'] is False and r['algorithm_run'] is False,'unqualified request')
    audit(a.view,a.normalization,a.source,r,a.out)
if __name__=='__main__':main()
