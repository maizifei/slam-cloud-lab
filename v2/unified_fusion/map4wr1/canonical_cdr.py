"""Deterministic CDR1 LE encoding for this exact Odometry message schema.
Alignment is relative to encapsulated data, padding initialized to zero.
Historical anchor and 17 map rows are checked against archived raw topic
digests (delivery epoch AND bytes). This does not alter measured sensor CDR.
"""
import base64,collections,hashlib,json,struct
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
A='/map/prior_anchor';M='/map/prior_pose'
COV=[0.]*36
for j in range(6):COV[7*j]=.25 if j<3 else .04
def encode(t,position,orientation,cov):
    t=int(t);assert len(position)==3 and len(orientation)==4 and len(cov)==36
    assert np.isfinite([*position,*orientation,*cov]).all() and abs(np.linalg.norm(orientation)-1)<1e-6
    b=bytearray()
    def align(n):b.extend(bytes((-len(b))%n))
    def string(s):
        align(4);v=s.encode('ascii')+b'\0';b.extend(struct.pack('<I',len(v)));b.extend(v)
    b.extend(struct.pack('<iI',t//10**9,t%10**9));string('prior_map');string('imu');align(8)
    b.extend(struct.pack('<85d',*position,*orientation,*cov,*([0.]*42)))
    return b'\0\1\0\0'+bytes(b)
def fingerprint(rows):
    h={};ts=collections.defaultdict(list)
    for n,t,b in rows:
        assert b[:4]==b'\0\1\0\0'
        s,ns=struct.unpack_from('<iI',b,4);assert ns<10**9
        h.setdefault(n,hashlib.sha256()).update(struct.pack('>QQ',t,len(b))+b);ts[n].append(s*10**9+ns)
    return {k:dict(count=len(ts[k]),sha256=v.hexdigest(),header_ns=ts[k]) for k,v in h.items()}
def build_historical(plan):
    T=np.array(plan['source_bootstrap']['T_map_imu_at_bootstrap']);q=Rotation.from_matrix(T[:3,:3]).as_quat()
    r=[(A,plan['approval_delivery_ns'],encode(plan['bootstrap_ns'],T[:3,3],q,[0.]*36))]
    for x in plan['map_rows']:
        v=x['record']['measurement'];r.append((M,x['delivery_ns'],encode(x['source_ns'],v['position_m'],v['orientation_xyzw'],COV)))
    return r
def save_historical(planfile,oldfile,out):
    p=json.loads(planfile.read_text());old=json.loads(oldfile.read_text());r=build_historical(p);fp=fingerprint(r)
    assert fp=={k:old[k] for k in (A,M)},(fp,{k:old[k] for k in (A,M)})
    payload=dict(stage='Map-4W-R1-recovered-exact-map-CDR',map_plan_sha256=hashlib.sha256(planfile.read_bytes()).hexdigest(),fingerprints=fp,rows=[dict(topic=n,delivery_ns=t,cdr_b64=base64.b64encode(b).decode()) for n,t,b in r],formal_accuracy=False,promotion=False)
    out.write_text(json.dumps(payload,indent=2)+'\n')
def load_historical(plan,oldinput):
    d=json.loads((H/'SPARSE_MAP_CDR.json').read_text())
    assert d['map_plan_sha256']==hashlib.sha256(plan.read_bytes()).hexdigest()
    r=[(x['topic'],int(x['delivery_ns']),base64.b64decode(x['cdr_b64'],validate=True)) for x in d['rows']]
    q=fingerprint(r);assert q==d['fingerprints']=={k:oldinput[k] for k in (A,M)}
    return r
def dense_rows(plan):
    r=[]
    for x in plan['map_rows']:
        v=x['record']['measurement'];r.append((M,x['delivery_ns'],encode(x['source_ns'],v['position_m'],v['orientation_xyzw'],COV)))
    return r
def verify_ros(rows,plan,out):
    # ROS deserialization and complete semantic check of every canonical record.
    # Also retain native serialization comparison, for diagnosis only.
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message,serialize_message
    expected={ (A,plan['bootstrap_ns']):(plan['approval_delivery_ns'],np.array(plan['source_bootstrap']['T_map_imu_at_bootstrap']),[0.]*36,None)}
    for r in plan['map_rows']:
        k=(M,r['source_ns']);assert k not in expected
        expected[k]=(r['delivery_ns'],np.array(r['T_map_imu']),COV,r['record']['measurement'])
    seen=set();native_diffs=[]
    for n,d,b in rows:
        msg=deserialize_message(b,Odometry);t=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec;k=(n,t);assert k in expected and k not in seen
        seen.add(k);delivery,T,cov,record=expected[k]
        assert d==delivery and msg.header.frame_id=='prior_map' and msg.child_frame_id=='imu'
        v=msg.pose.pose.position;q=msg.pose.pose.orientation;xyz=np.array([v.x,v.y,v.z]);quat=np.array([q.x,q.y,q.z,q.w])
        assert np.array_equal(xyz,T[:3,3]) and np.max(abs(Rotation.from_quat(quat).as_matrix()-T[:3,:3]))<1e-12
        if record is not None:assert np.array_equal(xyz,record['position_m']) and np.array_equal(quat,record['orientation_xyzw'])
        assert np.array_equal(msg.pose.covariance,cov) and np.array_equal(msg.twist.covariance,np.zeros(36))
        x=msg.twist.twist;assert [x.linear.x,x.linear.y,x.linear.z,x.angular.x,x.angular.y,x.angular.z]==[0.]*6
        native=serialize_message(msg);assert deserialize_message(native,Odometry)==msg
        native_diffs.append(dict(topic=n,source_ns=t,canonical_bytes=len(b),native_bytes=len(native),raw_equal=native==b,different_offsets=[i for i,(x,y) in enumerate(zip(native,b)) if x!=y],canonical_sha256=hashlib.sha256(b).hexdigest(),native_sha256=hashlib.sha256(native).hexdigest()))
    assert seen==set(expected)
    out.write_text(json.dumps(dict(all_decoded_fields_and_delivery_exact=True,rows=native_diffs,native_byte_comparator_not_a_gate=True),indent=2)+'\n')
if __name__=='__main__':
    import sys
    save_historical(*map(Path,sys.argv[1:]))
