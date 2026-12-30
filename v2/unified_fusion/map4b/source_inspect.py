"""Extract original IMU CDR receipts and reconstruct native filtered scan-end
epochs. Never rescale raw CDR or fabricate IMU during natural gaps."""
import csv,hashlib,json,math,sqlite3,struct,sys
from pathlib import Path
import numpy as np
def sha(b):return hashlib.sha256(b).hexdigest()
PT=np.dtype({'names':['offset','x','y','z','reflectivity','tag','line'],'formats':['<u4','<f4','<f4','<f4','u1','u1','u1'],'offsets':[0,4,8,12,16,17,18],'itemsize':20})
def custom_cdr(b):
    # XCDR1 little-endian, alignment relative to the encapsulation header.
    assert b[:2]==b'\x00\x01'
    s,ns,n=struct.unpack_from('<iII',b,4);assert n>0 and b[16+n-1]==0
    off=16+n;off+=(-(off-4))%8
    timebase,npoint=struct.unpack_from('<QI',b,off);off+=16
    length,=struct.unpack_from('<I',b,off);off+=4
    assert npoint==length and length>0 and 20*length-1<=len(b)-off<=20*length+3
    # last element does not necessarily carry alignment padding
    a=np.frombuffer(b+b'\0'*max(0,off+20*length-len(b)),dtype=PT,count=length,offset=off)
    return s,ns,timebase,a
def filtered_end(sec,ns,a):
    v=a[::3];dist=v['x']*v['x']+v['y']*v['y']+v['z']*v['z']
    # use the same subset mask, float32 range arithmetic and LAST retained offset
    a=a[::3];keep=(((a['tag']&0x30)==0x10)|((a['tag']&0x30)==0))&(dist>4.)&(dist<3600.)
    if not keep.any():return None,0
    end=float(sec)+float(ns)*1e-9+int(a['offset'][keep][-1])*1e-9
    s=math.floor(end)
    return s*10**9+int((end-s)*1e9),int(keep.sum())
def main(rt,out):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    out.mkdir(exist_ok=True,parents=True)
    m=json.loads((rt/'manifest.json').read_text());imu=[];clouds=[];h=hashlib.sha256()
    with sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as src,sqlite3.connect(out/'raw-imu.sqlite') as dest:
        dest.execute('CREATE TABLE packets(seq INTEGER PRIMARY KEY, topic TEXT, stamp_ns INTEGER, bag_ns INTEGER, data BLOB)')
        for seq,topic,t,b,data in src.execute('SELECT seq,topic,stamp_ns,bag_ns,data FROM packets ORDER BY seq'):
            if topic=='/livox/imu':
                msg=deserialize_message(data,Imu);a=msg.linear_acceleration;g=msg.angular_velocity
                assert msg.header.stamp.sec*10**9+msg.header.stamp.nanosec==t
                vals=[a.x,a.y,a.z,g.x,g.y,g.z];assert np.isfinite(vals).all()
                dest.execute('INSERT INTO packets VALUES(?,?,?,?,?)',(seq,topic,t,b,data))
                h.update(f'{seq}:{topic}:{t}:{b}\n'.encode());h.update(hashlib.sha256(data).digest())
                imu.append([t,b,msg.header.frame_id,*vals])
            else:
                assert topic=='/livox/lidar'
                s,n,tb,a=custom_cdr(data);assert s*10**9+n==t
                if len(clouds)==0 or len(clouds)%1000==0:
                    msg=deserialize_message(data,CustomMsg)
                    assert msg.point_num==len(msg.points)==len(a) and msg.timebase==tb
                    for i in [0,len(a)//2,len(a)-1]:
                        p=msg.points[i];z=a[i];assert (p.x,p.y,p.z,p.offset_time,p.reflectivity,p.tag,p.line)==(z['x'],z['y'],z['z'],z['offset'],z['reflectivity'],z['tag'],z['line'])
                end,count=filtered_end(s,n,a)
                clouds.append([seq,t,b,tb,len(a),end,count,sha(data)])
    assert len(imu)==m['counts']['/livox/imu'] and len(clouds)==m['counts']['/livox/lidar']
    with (out/'raw-imu.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','bag_ns','frame','ax_raw','ay_raw','az_raw','gx_raw','gy_raw','gz_raw']);w.writerows(imu)
    with (out/'raw-cloud-epochs.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['seq','header_ns','bag_ns','timebase_ns','raw_points','native_filtered_end_ns','native_filtered_points','cdr_sha256']);w.writerows(clouds)
    times=np.array([r[0] for r in imu],np.int64);d=np.diff(times);assert np.all(d>0)
    norms=np.linalg.norm(np.array([x[3:6] for x in imu]),axis=1)
    report=dict(dataset=m['dataset'],imu_count=len(imu),cloud_count=len(clouds),imu_frame=sorted({r[2] for r in imu}),
      acceleration_norm_raw_quantiles=np.quantile(norms,[0,.05,.5,.95,1]).tolist(),
      first_1s_raw_norm_quantiles=np.quantile(norms[times-times[0]<10**9],[0,.5,1]).tolist(),
      imu_gap_max_ns=int(d.max()),imu_gaps_over_100ms=[[int(times[i]),int(times[i+1])] for i in np.flatnonzero(d>100_000_000)],
      imu_cdr_stream_sha256=h.hexdigest(),native_end_reconstructed_from_last_range_tag_filtered_offset=True,
      raw_units_not_automatically_converted=True,physical_imu_scale_and_extrinsic_pending=True,gnss=False,reference=False)
    (out/'raw-source.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
