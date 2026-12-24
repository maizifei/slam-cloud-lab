#!/usr/bin/env python3
"""Prepare a versioned i2Nav-Robot building00 ROS2 dataset without touching source files.
A=ADIS16465 FRD, L=MID360 optical FLU, I=MID360 internal IMU FLU, N=NED, E=ENU.
T_X_Y maps coordinates in Y into X. Truth is evaluation-only.
"""
import argparse
import os
import collections
import hashlib
import json
import pathlib
import struct
import time
import numpy as np
import yaml
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Reader, Writer
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

OFFSET = 37_000_000_000
POINT = '/livox/mid360/points'
IMU = '/livox/mid360/imu'
CLOUD_TYPE = 'livox_ros_driver2/msg/CustomMsg'
POINT_TYPE = 'livox_ros_driver2/msg/CustomPoint'
GPS_EPOCH = 315964800
GPS_UTC = 18
D = np.diag([1., -1., -1.])
E_N = np.array([[0.,1.,0.],[1.,0.,0.],[0.,0.,-1.]])
P_L_I = np.array([.011,.02329,-.04412])

def digest(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()

def read_json(p):
    return json.loads(p.read_text())

def write_json(p, obj):
    p.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n')

def verify_hashes(root):
    for name, expected in read_json(root/'sha256.json').items():
        assert digest(root/name)==expected, name

def stamp(m):
    return int(m.header.stamp.sec)*10**9 + int(m.header.stamp.nanosec)

def renamed(t):
    return t.replace('livox_ros_driver/', 'livox_ros_driver2/')

def target_store():
    store = get_typestore(Stores.ROS2_JAZZY)
    store.register(get_types_from_msg('uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n', POINT_TYPE))
    store.register(get_types_from_msg('std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\nlivox_ros_driver2/CustomPoint[] points\n', CLOUD_TYPE))
    return store

def point_payload(raw):
    # ROS1 fixed wire layout: seq/u32, stamp/sec/u32, stamp/nsec/u32,
    # frame_id length/u32 + bytes, then CustomMsg.timebase/u64.
    _,sec,nsec,length = struct.unpack_from('<IIII',raw,0)
    pos = 16+length
    old = struct.unpack_from('<Q',raw,pos)[0]
    h = sec*10**9+nsec
    assert abs(old-OFFSET-h)<1000,(old,h,pos,length)
    out = bytearray(raw)
    struct.pack_into('<Q',out,pos,old-OFFSET)
    return memoryview(out), h, old-OFFSET

def imu_flu(msg):
    # Imu vectors use sensor body coordinates, not a world frame.
    for v in (msg.linear_acceleration,msg.angular_velocity):
        v.y=-v.y; v.z=-v.z
    for n in ('linear_acceleration_covariance','angular_velocity_covariance','orientation_covariance'):
        cov=getattr(msg,n)
        if cov[0]!=-1:
            setattr(msg,n,(D@np.asarray(cov).reshape(3,3)@D).reshape(9))
    q=msg.orientation
    valid=msg.orientation_covariance[0]!=-1 and np.isfinite([q.x,q.y,q.z,q.w]).all() and abs(np.linalg.norm([q.x,q.y,q.z,q.w])-1)<1e-3
    if valid:
        q.x,q.y,q.z,q.w=q.w,q.z,-q.y,-q.x
    else:
        # No orientation estimate: mark unavailable per sensor_msgs/Imu.
        q.x,q.y,q.z,q.w=0.,0.,0.,1.
        msg.orientation_covariance=np.array([-1.,0.,0.,0.,0.,0.,0.,0.,0.])
    msg.header.frame_id='mid360_imu_flu'
    return valid

def qmul(a,b):
    a=np.asarray(a); b=np.asarray(b)
    av,aw=a[...,:3],a[...,3:4]; bv,bw=b[...,:3],b[...,3:4]
    return np.concatenate((aw*bv+bw*av+np.cross(av,bv),aw*bw-np.sum(av*bv,axis=-1,keepdims=True)),axis=-1)

def qrot(q,v):
    q=np.asarray(q)
    cross=2*np.cross(q[...,:3],v)
    return v+q[...,3:4]*cross+np.cross(q[...,:3],cross)

def matrix_quat(R):
    # Eigenvalue method; works around 180-degree rotations.
    K=np.array([[R[0,0]-R[1,1]-R[2,2],R[0,1]+R[1,0],R[0,2]+R[2,0],R[2,1]-R[1,2]],
                [R[0,1]+R[1,0],R[1,1]-R[0,0]-R[2,2],R[1,2]+R[2,1],R[0,2]-R[2,0]],
                [R[0,2]+R[2,0],R[1,2]+R[2,1],R[2,2]-R[0,0]-R[1,1],R[1,0]-R[0,1]],
                [R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1],np.trace(R)]])
    _, V=np.linalg.eigh(K)
    q=V[:,-1]
    assert np.allclose(np.column_stack([qrot(q,k) for k in np.eye(3)]), R, atol=1e-6)
    return q

def transform_truth(src,out,metadata):
    c=yaml.safe_load((src/'calibration.yaml').read_text())
    T_A_L=np.array(c['lidar']['mid360']['T_lidar_imu'])
    T_A_I=T_A_L.copy()
    T_A_I[:3,3]+=T_A_L[:3,:3]@P_L_I
    R_A_I=T_A_I[:3,:3]
    assert np.linalg.det(R_A_I)>.999 and np.linalg.norm(R_A_I.T@R_A_I-np.eye(3))<1e-5
    lever=np.linalg.solve(R_A_I,np.asarray(c['adis16465']['gnss_lever'])-T_A_I[:3,3])
    file=next((src/os.environ['SEQUENCE']).glob('*_trajectory.csv'))
    tr=np.loadtxt(file,ndmin=2)
    assert tr.shape[1]==8 and np.isfinite(tr).all()
    repair=None
    d=np.diff(tr[:,0])
    if not (d>0).all():
        seq=os.environ['SEQUENCE']
        assert seq in ('street00','street02') and np.flatnonzero(d<=0).tolist()==[0] and d[0]==0
        assert len(tr)=={'street00':277083,'street02':277103}[seq]
        assert tr[0,0]=={'street00':96820.0086,'street02':111890.0082}[seq]
        assert np.linalg.norm(tr[0,1:4]-tr[1,1:4])<.005
        import hashlib
        repair=dict(policy='retain_first_drop_second_initial_duplicate',source_sha256=hashlib.sha256(file.read_bytes()).hexdigest(),removed_index=1,removed_row=tr[1].tolist(),retained_row=tr[0].tolist())
        tr=np.delete(tr,1,axis=0)
    assert (np.diff(tr[:,0])>0).all()
    week=(metadata['start_ns']//10**9+GPS_UTC-GPS_EPOCH)//604800
    base=week*604800+GPS_EPOCH-GPS_UTC
    assert 2300 <= week <= 2500
    t=tr[:,0]+base
    q_N_A=tr[:,4:8]/np.linalg.norm(tr[:,4:8],axis=1,keepdims=True)
    q_A_I=matrix_quat(R_A_I)
    q_E_N=matrix_quat(E_N)
    q_E_I=qmul(qmul(q_E_N,q_N_A),q_A_I)
    q_E_I/=np.linalg.norm(q_E_I,axis=1,keepdims=True)
    # Continuous quaternion signs aid plotting/interpolation, not physical pose.
    signs=np.ones(len(q_E_I))
    signs[1:]=np.cumprod(np.where(np.sum(q_E_I[1:]*q_E_I[:-1],axis=1)<0,-1.,1.))
    q_E_I*=signs[:,None]
    p_N_I=tr[:,1:4]+qrot(q_N_A,T_A_I[:3,3])
    p_E_I=p_N_I@E_N.T
    assert np.max(np.abs(np.linalg.norm(q_E_I,axis=1)-1))<1e-9
    assert np.allclose(qrot(q_E_I,[1.,0.,0.]),qrot(q_N_A,qrot(q_A_I,[1.,0.,0.]))@E_N.T,atol=1e-8)
    assert np.allclose(p_E_I@E_N-qrot(q_N_A,T_A_I[:3,3]),tr[:,1:4],atol=1e-8)
    keep=(t>=metadata['start_ns']/1e9)&(t<=metadata['end_ns']/1e9)
    assert keep.sum()>1000
    t,p_E_I,q_E_I,tr=t[keep],p_E_I[keep],q_E_I[keep],tr[keep]
    np.savetxt(out/'truth_mid360_enu_flu.tum',np.column_stack((t,p_E_I,q_E_I)),fmt=['%.6f']+['%.9f']*7)
    np.savetxt(out/'truth_adis_ned_unix.tum',np.column_stack((t,tr[:,1:])),fmt=['%.6f']+['%.9f']*7)
    T_I_L=np.eye(4); T_I_L[:3,3]=-P_L_I
    contract={'sequence':os.environ['SEQUENCE'],'truth_evaluation_only':True,'truth_frame':'ENU world, MID360 internal IMU FLU body, xyzw','gnss_frame':'WGS84 original NavSatFix; no heading measurement inferred','source_truth_frame':'NED world, ADIS16465 FRD body','gps_week':int(week),'sow_to_unix_add_seconds':int(base),'truth_rows':len(tr),'truth_unix_start':float(t[0]),'truth_unix_end':float(t[-1]),'T_I_L':T_I_L.tolist(),'T_A_L':T_A_L.tolist(),'T_A_I':T_A_I.tolist(),'gnss_lever_I_m':lever.tolist(),'lidar_topic':POINT,'imu_topic':IMU,'imu_frame_id':'mid360_imu_flu','lidar_frame_id':'mid360','gps_primary_topic':'/novatel/oem7/fix','gps_secondary_topic':'/ublox/f9p/fix','lidar_stamp_semantics':'scan_start; offset_time ns; scan_end=start+max(offset_time)','timebase_subtract_ns':OFFSET,'extrinsic_policy':'official ADIS-to-LiDAR matrix, not duplicated quaternion; vendor nominal internal chip translation; validate in LIO baseline','global_origin_policy':'local ENU truth origin not assumed equal to estimator GNSS datum; evaluate with explicit alignment','recommended_short_window_s':[30,150]}
    if repair is not None: contract['reference_repair']=repair
    write_json(out/'contract.json',contract)
    return contract

def prepare(src,out):
    verify_hashes(src)
    source_counts=read_json(src/'counts.json')
    assert set(source_counts)=={POINT,IMU,'/novatel/oem7/fix','/ublox/f9p/fix'}
    expected=dict(source_counts)
    drop=0
    out.mkdir()
    store=target_store()
    counts=collections.Counter(); seen=collections.Counter(); samples=collections.Counter(); orientation=collections.Counter()
    first={}; last={}; min_delta=10**12; max_delta=-10**12; started=time.monotonic()
    with AnyReader([src/os.environ['SEQUENCE']/(os.environ['SEQUENCE']+'.bag')]) as reader:
        selected=[c for c in reader.connections if c.topic in source_counts]
        imu_first=next(reader.messages(connections=[c for c in selected if c.topic==IMU]))[1]
        with Writer(out/'bag',version=9) as writer:
            mapping={c.id:writer.add_connection(c.topic,renamed(c.msgtype),typestore=store) for c in selected}
            for c,t,raw in reader.messages(connections=selected):
                idx=seen[c.topic]; seen[c.topic]+=1; typ=mapping[c.id].msgtype
                if c.topic==POINT:
                    if idx==0 and t<imu_first:
                        drop=1; expected[POINT]-=1
                        # C1: only the first scan begins before the first IMU sample.
                        continue
                    patched,header,corrected=point_payload(raw)
                    assert header==t
                    delta=corrected-header
                    min_delta=min(min_delta,delta); max_delta=max(max_delta,delta)
                    encoded=store.ros1_to_cdr(patched,typ)
                    if idx<4 or idx%1000==0:
                        old=reader.deserialize(raw,c.msgtype)
                        new=store.deserialize_cdr(encoded,typ)
                        assert new.timebase==old.timebase-OFFSET and stamp(new)==stamp(old)
                        assert new.point_num==old.point_num==len(new.points)==len(old.points)
                        for a,b in zip(old.points,new.points):
                            assert (a.offset_time,a.x,a.y,a.z,a.reflectivity,a.tag,a.line)==(b.offset_time,b.x,b.y,b.z,b.reflectivity,b.tag,b.line)
                        samples[c.topic]+=1
                elif c.topic==IMU:
                    encoded=store.ros1_to_cdr(raw,typ)
                    msg=store.deserialize_cdr(encoded,typ)
                    old_acc=np.array([msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z])
                    old_gyro=np.array([msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z])
                    valid=imu_flu(msg)
                    orientation['valid' if valid else 'unavailable']+=1
                    encoded=store.serialize_cdr(msg,typ)
                    if idx<3 or idx%1000==0:
                        new=store.deserialize_cdr(encoded,typ)
                        assert stamp(new)==t and new.header.frame_id=='mid360_imu_flu'
                        assert np.allclose([new.linear_acceleration.x,new.linear_acceleration.y,new.linear_acceleration.z],D@old_acc)
                        assert np.allclose([new.angular_velocity.x,new.angular_velocity.y,new.angular_velocity.z],D@old_gyro)
                        samples[c.topic]+=1
                else:
                    # Preserve GNSS status, covariance, LLH and timestamps verbatim.
                    encoded=store.ros1_to_cdr(raw,typ)
                    if idx<3 or idx%1000==0:
                        old=reader.deserialize(raw,c.msgtype)
                        new=store.deserialize_cdr(encoded,typ)
                        assert stamp(new)==stamp(old) and (new.latitude,new.longitude,new.altitude)==(old.latitude,old.longitude,old.altitude)
                        assert new.status.status==old.status.status and new.status.service==old.status.service
                        assert new.position_covariance_type==old.position_covariance_type and np.array_equal(new.position_covariance,old.position_covariance)
                        samples[c.topic]+=1
                writer.write(mapping[c.id],t,encoded)
                counts[c.topic]+=1; first.setdefault(c.topic,t); last[c.topic]=t
                if sum(counts.values())%50000==0:
                    print('progress',dict(counts),round(time.monotonic()-started,1),flush=True)
    assert dict(seen)==source_counts and dict(counts)==expected
    actual=collections.Counter(); actual_first={}; actual_last={}
    with Reader(out/'bag') as reader:
        for c,t,raw in reader.messages():
            if actual[c.topic]<3 or actual[c.topic]%1000==0:
                m=store.deserialize_cdr(raw,c.msgtype)
                if c.topic==POINT: assert abs(int(m.timebase)-stamp(m))<1000
                if c.topic==IMU: assert m.header.frame_id=='mid360_imu_flu'
            actual[c.topic]+=1; actual_first.setdefault(c.topic,t); actual_last[c.topic]=t
        assert actual==counts and first==actual_first and last==actual_last
        metadata={'counts':dict(counts),'source_counts':source_counts,'dropped_first_lidar_scan':drop,'samples':dict(samples),'imu_orientation':dict(orientation),'corrected_timebase_minus_header_ns':[min_delta,max_delta],'first_ns':first,'last_ns':last,'start_ns':reader.start_time,'end_ns':reader.end_time,'bag_bytes':sum(p.stat().st_size for p in (out/'bag').rglob('*') if p.is_file()),'elapsed_s':time.monotonic()-started}
    transform_truth(src,out,metadata)
    write_json(out/'conversion.json',metadata)
    write_json(out/'sha256.json',{str(p.relative_to(out)):digest(p) for p in sorted(out.rglob('*')) if p.is_file()})
    verify_hashes(out)
    print('CONVERSION',json.dumps(metadata),flush=True)
    print('CONTRACT',(out/'contract.json').read_text(),flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--source',type=pathlib.Path,default=pathlib.Path('prepared'))
    p.add_argument('--output',type=pathlib.Path,default=pathlib.Path('i2nav_ready'))
    p.add_argument('--verify-only',action='store_true')
    a=p.parse_args()
    if a.verify_only:
        verify_hashes(a.output)
        print('VERIFIED', (a.output/'conversion.json').read_text(),flush=True)
    else:
        prepare(a.source,a.output)
