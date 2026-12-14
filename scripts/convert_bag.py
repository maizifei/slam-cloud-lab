#!/usr/bin/env python3
"""Read official SQLite DB3; validate CDR with ROS2 classes, preserve stamps."""
import argparse, bisect, json, math, sqlite3, statistics
from pathlib import Path
import rosbag2_py as rb
from rclpy.serialization import deserialize_message, serialize_message
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu, NavSatFix

def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec*1e-9

def main():
    p=argparse.ArgumentParser()
    p.add_argument('db');p.add_argument('rtk');p.add_argument('out')
    p.add_argument('--duration',type=float,default=120); p.add_argument('--evidence',required=True)
    p.add_argument('--allow-invalid-lidar',action='store_true',help='Explicitly allow bounded dropping of invalid count/empty LiDAR messages; never repair point arrays')
    a=p.parse_args()
    invalid=[]; consecutive=0; max_consecutive=0
    audit=Path(a.evidence).with_name('invalid_lidar_frames.jsonl')
    if a.allow_invalid_lidar:audit.write_text('')
    data=[list(map(float,l.split())) for l in Path(a.rtk).read_text().splitlines() if l.strip() and not l.startswith('#')]
    times=[v[0] for v in data]
    if not all(x<y for x,y in zip(times,times[1:])): raise ValueError('nonmonotonic RTK sidecar')
    con=sqlite3.connect(f'file:{Path(a.db).resolve()}?mode=ro',uri=True)
    topics={n:(i,t) for i,n,t in con.execute('select id,name,type from topics')}
    expected={'/livox/lidar':'livox_ros_driver/msg/CustomMsg','/livox/imu':'sensor_msgs/msg/Imu','/gnss/fix':'sensor_msgs/msg/NavSatFix'}
    for n,t in expected.items():
        if topics[n][1]!=t: raise ValueError(f'{n}: {topics[n]} != {t}')
    remap={'/livox/lidar':('/rtk/livox_lidar','livox_ros_driver2/msg/CustomMsg',CustomMsg),
           '/livox/imu':('/livox/imu','sensor_msgs/msg/Imu',Imu),
           '/gnss/fix':('/rtk/fixed','sensor_msgs/msg/NavSatFix',NavSatFix)}
    byid={topics[n][0]:n for n in expected}
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=a.out,storage_id='sqlite3'),rb.ConverterOptions('cdr','cdr'))
    for i,(n,t,_) in enumerate(remap.values(),1):
        w.create_topic(rb.TopicMetadata(id=i,name=n,type=t,serialization_format='cdr'))
    start=con.execute('select min(timestamp) from messages').fetchone()[0]
    end=start+int(a.duration*1e9) if a.duration>0 else 2**63-1
    counts={n:0 for n in expected}; written={n:0 for n in expected}; bad=0; used=set(); norms=[]; rates=[]; gyro=[]; last={}
    imu_scale=None; init_buf=[]; static_checked=False
    # Determine unit and stillness from first second before any write.
    for (blob,) in con.execute('select data from messages where topic_id=? and timestamp>=? and timestamp<? order by timestamp',(topics['/livox/imu'][0],start,start+1_000_000_000)):
        m=deserialize_message(blob,Imu);v=m.linear_acceleration;g=m.angular_velocity
        norms.append(math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z));gyro.append(math.sqrt(g.x*g.x+g.y*g.y+g.z*g.z))
    if len(norms)<100: raise ValueError('insufficient startup IMU')
    median=statistics.median(norms);imu_scale=9.80665 if .7<median<1.3 else 1.0 if 7<median<13 else None
    if imu_scale is None: raise ValueError(f'unknown IMU unit: {median}')
    if statistics.pstdev(norms)*imu_scale>.3 or statistics.median(gyro)>.1: raise ValueError('initial IMU not stationary enough')
    for tid,ts,blob in con.execute('select topic_id,timestamp,data from messages where timestamp>=? and timestamp<? and topic_id in (?,?,?) order by timestamp,id',(start,end,*byid)):
        n=byid[tid]; new,typ,cls=remap[n];counts[n]+=1
        m=deserialize_message(blob,cls); t=stamp(m)
        if n in last and t<=last[n]: raise ValueError(f'nonmonotonic sensor timestamp: {n} {t}')
        last[n]=t
        if n=='/livox/lidar':
            # CustomMsg in driver1 and driver2 has equal fields; check count, timing, sample finite values.
            if m.point_num!=len(m.points) or not m.points:
                row={'record_timestamp_ns':ts,'sensor_timestamp_s':t,'declared_points':int(m.point_num),'actual_points':len(m.points),'reason':'empty' if not m.points else 'count_mismatch'}
                print('INVALID_LIDAR',json.dumps(row),flush=True)
                if not a.allow_invalid_lidar:raise ValueError('invalid Livox point count')
                invalid.append(row);consecutive+=1;max_consecutive=max(consecutive,max_consecutive)
                with audit.open('a') as f:f.write(json.dumps(row)+'\n')
                # Absolute guard protects against wholesale loss before final ratio check.
                if len(invalid)>20 or consecutive>5:raise ValueError('invalid LiDAR loss guard exceeded')
                continue
            consecutive=0
            for pt in (m.points[0],m.points[len(m.points)//2],m.points[-1]):
                if not all(math.isfinite(x) for x in (pt.x,pt.y,pt.z)) or pt.offset_time>1_000_000_000: raise ValueError('invalid Livox sample')
        elif n=='/livox/imu':
            m.linear_acceleration.x*=imu_scale;m.linear_acceleration.y*=imu_scale;m.linear_acceleration.z*=imu_scale
        else:
            k=bisect.bisect_left(times,t); candidates=[i for i in (k-1,k) if 0<=i<len(times)]
            j=min(candidates,key=lambda i:abs(times[i]-t))
            if abs(times[j]-t)>.02 or j in used:bad+=1;continue
            used.add(j)
            _,lat,lon,h,status,_=data[j]
            if abs(m.latitude-lat)>1e-6 or abs(m.longitude-lon)>1e-6 or abs(m.altitude-h)>.5:
                raise ValueError('bag GNSS and sidecar position disagree')
            if int(status)!=4:continue
        w.write(new,serialize_message(m),ts);written[n]+=1
    del w; con.close()
    summary={'input':counts,'written':written,'gnss_unmatched':bad,'imu_start_norm_median':median,
             'imu_scale_to_si':imu_scale,'imu_start_norm_std_si':statistics.pstdev(norms)*imu_scale,
             'imu_start_gyro_norm_median':statistics.median(gyro),'duration_limit_s':a.duration,'invalid_lidar_count':len(invalid),'invalid_lidar_max_consecutive':max_consecutive,'invalid_lidar_fraction':len(invalid)/max(1,counts['/livox/lidar']),'invalid_lidar_policy_enabled':a.allow_invalid_lidar}
    Path(a.evidence).write_text(json.dumps(summary,indent=2))
    print(summary)
    if len(invalid)>0 and len(invalid)/counts['/livox/lidar']>.002:raise ValueError('invalid LiDAR fraction exceeds 0.2%')
    if written['/livox/lidar']+len(invalid)!=counts['/livox/lidar']:raise ValueError('LiDAR frame accounting mismatch')
    if written['/livox/lidar']<10 or written['/livox/imu']<100 or written['/gnss/fix']<10: raise ValueError('not enough input')
    if bad>max(5,counts['/gnss/fix']*.05):raise ValueError('GNSS quality matching too incomplete')
if __name__=='__main__':main()
