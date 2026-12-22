"""Prepare exact frozen source /livox/imu only. No LIO/GNSS/reference recomputation."""
import argparse,csv,hashlib,json,math,sqlite3,statistics,struct,sys
from pathlib import Path
from map_bridge_gate import require,stamp
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'data/integrity'))
from bag_semantic import payload
from bag_logical import blob,canon,sha
from c0a_prepare import member
import zipfile
HERE=Path(__file__).resolve().parent

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--db',type=Path,required=True);p.add_argument('--fixture',type=Path,required=True)
    p.add_argument('--c0a',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    r=json.loads((HERE/'a2c0b1-request.json').read_text()); s=r['source']
    require(r['gnss_enabled'] is False and r['promotion'] is False,'experiment isolation')
    require(sha(a.c0a)==r['prior_c0a']['digest'],'C0-A ZIP SHA')
    with zipfile.ZipFile(a.c0a) as z:
        qraw=member(z,'qualification.json');q=json.loads(qraw)
        require(hashlib.sha256(qraw).hexdigest()==r['prior_c0a']['qualification_sha256'],'C0-A qualification SHA')
        require(q['ros_transport_pass'] and q['diagnostic_poses']==343 and q['hf_factors']==0 and not q['promotion'],'C0-A gate')
    req=json.loads((HERE/'a2c0a-request.json').read_text())
    require(sha(a.fixture/'local.txt')==req['local_pose_sha256'],'LIO lock')
    local=[stamp(x.split()[0]) for x in (a.fixture/'local.txt').read_text().splitlines()]
    require(len(local)==581 and all(x<y for x,y in zip(local,local[1:])),'LIO tape')
    cutoff=local[-1]+r['imu_tape_tail_ns']
    require(a.db.stat().st_size==s['bytes'] and sha(a.db)==s['sha256'],'raw source lock')
    lock=json.loads((HERE/'rtk-semantic-lock-r4.json').read_text())['logical']['topics']['/livox/imu']
    require(lock['count']==s['imu_count'] and lock['ordered_sha256']==s['imu_semantic_sha256'],'historical lock')
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    h=hashlib.sha256();blob(h,canon(lock['schema']))
    count=0; first=last=prev_header=None; tape=[];startup_norm=[];startup_gyro=[];frames=set()
    with sqlite3.connect(a.db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as con:
        rows=con.execute("select id,type,serialization_format from topics where name='/livox/imu'").fetchall()
        require(len(rows)==1 and rows[0][1:]==('sensor_msgs/msg/Imu','cdr'),'source IMU topic')
        start=con.execute('select min(timestamp) from messages').fetchone()[0]
        # Exactly the frozen converter's timestamp,id order. No other topic payload is read.
        for t,b in con.execute('select timestamp,data from messages where topic_id=? order by timestamp,id',(rows[0][0],)):
            m=deserialize_message(b,Imu);ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec
            require(prev_header is None or ns>prev_header,'IMU header nonmonotonic')
            require(last is None or t>=last,'record nonmonotonic');prev_header=ns
            acc=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]
            gyr=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]
            require(all(math.isfinite(v) for v in acc+gyr),'non-finite IMU')
            if t<start+10**9:startup_norm.append(math.sqrt(sum(v*v for v in acc)));startup_gyro.append(math.sqrt(sum(v*v for v in gyr)))
            # Converter scale=1; semantic identity verifies every decoded field including covariance.
            h.update(struct.pack('<q',t));blob(h,payload(m,'sensor_msgs/msg/Imu'))
            first=t if first is None else first;last=t;count+=1
            if ns<=cutoff:
                frames.add(m.header.frame_id)
                tape.append([t,ns,*acc,*gyr])
    median=statistics.median(startup_norm)
    require(len(startup_norm)>=100 and 7<median<13 and statistics.pstdev(startup_norm)<.3 and statistics.median(startup_gyro)<.1 and s['imu_scale_to_si']==1.,'unit/stationary guard')
    require(count==lock['count'] and first==int(lock['first_record_ns']) and last==int(lock['last_record_ns']) and h.hexdigest()==lock['ordered_sha256'],'full decoded IMU differs from normalized lock')
    require(tape[0][1]<local[0] and tape[-1][1]>local[-1] and len(frames)==1,'short window coverage/frame')
    gaps=[b[1]-a[1] for a,b in zip(tape,tape[1:])]
    require(gaps and max(gaps)<=50_000_000,'IMU tape gap >50ms')
    a.out.mkdir(parents=True,exist_ok=True)
    tmp=a.out/'imu.csv.tmp'
    with tmp.open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['record_ns','header_ns','ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps'])
        w.writerows(tape)
    tmp.replace(a.out/'imu.csv')
    receipt=dict(experiment_id=r['experiment_id'],source_sha256=s['sha256'],source_bytes=s['bytes'],semantic_sha256=h.hexdigest(),full_imu_count=count,source_scale_to_si=1.0,scope='only original IMU payloads, through frozen LIO end plus 250ms',tape_count=len(tape),first_header_ns=str(tape[0][1]),last_header_ns=str(tape[-1][1]),first_lio_ns=str(local[0]),last_lio_ns=str(local[-1]),max_gap_ns=max(gaps),frame_id=next(iter(frames)),start_acc_norm_median=median,imu_tape_sha256=sha(a.out/'imu.csv'),local_pose_sha256=req['local_pose_sha256'],prior_c0a=r['prior_c0a'],gnss_payload_read=False,reference_read=False,hf_run=False,promotion=False)
    (a.out/'input-audit.json').write_text(json.dumps(receipt,indent=2,sort_keys=True)+'\n')
    print(json.dumps(receipt),flush=True)
if __name__=='__main__':main()
