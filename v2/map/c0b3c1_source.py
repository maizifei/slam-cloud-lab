"""Qualify full-duration standalone LIO source, not fusion accuracy.

Only sensor messages are decoded here; the frozen normalization's entire
semantic lock is independently validated before this module runs.
"""
import argparse,csv,hashlib,json,math,re,sqlite3,statistics,struct,sys
from pathlib import Path

HERE=Path(__file__).resolve().parent
OUT=Path('evidence/v2-map-split-a2a')
CAP=Path('split-private')
TAPE=Path('full-source')
REQ=HERE/'a2c0b3c1-request.json'

def require(condition,message):
    if not condition:raise ValueError(message)
def read(path):return json.loads(path.read_text())
def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2,sort_keys=True,allow_nan=False)+'\n')
def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(2**20),b''):h.update(b)
    return h.hexdigest()
def header_ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec

def prepare(r):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    sys.path.insert(0,str(HERE.parent/'data/integrity'))
    from bag_semantic import payload
    from bag_logical import blob,canon
    lock=read(HERE/'rtk-semantic-lock-r4.json')['logical']['topics']
    sem=read(OUT/'data-evidence/bag_audit.json')
    require(sem['semantic_equal'] and sem['current']['logical']['topics']['/livox/imu']['ordered_sha256']==r['imu_semantic_sha256'],'full normalized bag semantic audit')
    db=Path('runner-input/sensors/converted_0.db3')
    require(sha(db)==sem['current']['file_sha256'],'sensor DB identity')
    TAPE.mkdir(exist_ok=False)
    vals={'imu':[],'lidar':[]};frames=set();norms=[];gyros=[]
    h=hashlib.sha256();blob(h,canon(lock['/livox/imu']['schema']))
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c,(TAPE/'imu.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(('record_ns','header_ns','ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps'))
        for rec,raw in c.execute("select messages.timestamp,messages.data from messages join topics on messages.topic_id=topics.id where topics.name='/livox/imu' order by messages.timestamp,messages.id"):
            m=deserialize_message(raw,Imu);ns=header_ns(m);a=[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z];g=[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z]
            require(not vals['imu'] or ns>vals['imu'][-1],'IMU header order')
            require(all(math.isfinite(x) for x in a+g),'IMU finite')
            h.update(struct.pack('<q',rec));blob(h,payload(m,'sensor_msgs/msg/Imu'))
            if len(vals['imu'])<200:norms.append(math.sqrt(sum(x*x for x in a)));gyros.append(math.sqrt(sum(x*x for x in g)))
            vals['imu'].append(ns);frames.add(m.header.frame_id);w.writerow([rec,ns,*a,*g])
        for (raw,) in c.execute("select messages.data from messages join topics on messages.topic_id=topics.id where topics.name='/rtk/livox_lidar' order by messages.timestamp,messages.id"):
            vals['lidar'].append(header_ns(deserialize_message(raw,CustomMsg)))
    require(len(vals['imu'])==r['imu_count'] and len(vals['lidar'])==r['lidar_count'] and h.hexdigest()==r['imu_semantic_sha256'],'complete source counts/IMU semantic identity')
    require(len(frames)==1 and 7<statistics.median(norms)<13 and statistics.pstdev(norms)<.3 and statistics.median(gyros)<.1,'stationary SI guard')
    for k,v in vals.items():
        require(all(a<=b for a,b in zip(v,v[1:])),'reversed sensor headers')
        (OUT/f'expected_{k}.stamps').write_text(''.join(f'{x//10**9} {x%10**9}\n' for x in v))
    write(OUT/'full-imu-source.json',dict(imu_semantic_sha256=h.hexdigest(),imu_count=len(vals['imu']),lidar_count=len(vals['lidar']),first_imu_header_ns=str(vals['imu'][0]),last_imu_header_ns=str(vals['imu'][-1]),imu_max_gap_ns=max(b-a for a,b in zip(vals['imu'],vals['imu'][1:])),frame_id=next(iter(frames)),imu_csv_sha256=sha(TAPE/'imu.csv'),sensor_db_sha256=sem['current']['file_sha256'],startup_acceleration_median=statistics.median(norms),gnss_replayed=False,query_reference_read=False))

def track(path,packets=False):
    rows={}
    for line in path.read_text().splitlines():
        a=line.split()
        if packets:a=a[1:]
        t=int(a[0]);v=list(map(float,a[1:]))
        require(len(v)==7 and all(math.isfinite(x) for x in v) and abs(math.sqrt(sum(x*x for x in v[3:]))-1)<.002,'finite normalized pose')
        require(not rows or t>next(reversed(rows)),'nonmonotonic pose')
        rows[t]=v
    return rows

def qualify(r):
    import numpy as np
    from startup_diag import parse,receipt
    from native import check_input
    from full_r4 import verify
    plan=read(OUT/'resolved-plan.json');sem=read(OUT/'data-evidence/bag_audit.json')
    require(verify(plan,sem['current'],check_input(Path('runner-input'))['files'])==sem,'post-replay semantic lock')
    imu=read(OUT/'full-imu-source.json')
    deliveries={}
    for k in ('imu','lidar'):
        v,bad=parse(OUT/f'expected_{k}.stamps');require(not bad,'expected stamps invalid')
        deliveries[k]=receipt(v,*parse(CAP/f'{k}.stamps'))
    require(all(v['exact_ordered_match'] for v in deliveries.values()),'full sensor transport mismatch')
    for k in ('imu','lidar'):
        prior,bad=parse(Path('prefix-private')/f'{k}.stamps');now,err=parse(CAP/f'{k}.stamps')
        require(not bad and not err and now[:len(prior)]==prior,'historical exact sensor callback prefix mismatch: '+k)
    require(sha(OUT/'mapping.yaml')==r['prefix']['mapping_config_sha256'] and sha(OUT/'sensor_qos.yaml')==r['prefix']['sensor_qos_sha256'],'configuration changed after replay')
    graph=read(CAP/'qualification.json')
    require(graph.get('qualification_pass') and all(any(x['name']=='super_lio' and x['reliability']=='1' for x in graph['sensor_subscriptions'][t]) for t in ('/livox/imu','/rtk/livox_lidar')),'reliable graph barrier')
    local=track(CAP/'local.txt');dense=track(CAP/'dense/packets.txt',True);ds=track(CAP/'packets.txt',True)
    require(len(local)>=r['min_lio_samples'] and len(dense)>=r['min_dense_packets'],'insufficient source coverage')
    require(all(t in local and max(abs(x-y) for x,y in zip(v,local[t]))<=1e-7 for t,v in dense.items()),'dense scan/odom pose identity')
    require(all(t in dense and v==dense[t] for t,v in ds.items()) and len(ds)>=.99*len(dense),'paired density identity')
    lts=list(local);pts=list(dense);duration=(lts[-1]-lts[0])/1e9
    require(duration>=r['min_duration_s'] and int(imu['first_imu_header_ns'])<lts[0] and int(imu['last_imu_header_ns'])>=lts[-1],'source duration/IMU coverage')
    max_gap=max(b-a for a,b in zip(lts,lts[1:]))/1e9
    max_pktgap=max(b-a for a,b in zip(pts,pts[1:]))/1e9
    max_step=max(math.dist(a[:3],b[:3]) for a,b in zip(local.values(),list(local.values())[1:]))
    require(max_gap<=1 and max_pktgap<=3 and max_step<=2,'local discontinuity')
    timing=[(float(a),float(b)) for a,b in re.findall(r'MAP_SPLIT_PACKET state_stamp=([\d.]+) scan_end=([\d.]+) points=\d+', (CAP/'lio.log').read_text(errors='replace'))]
    require(len(timing) in (len(pts),len(pts)+1),'publication count')
    timing=timing[len(timing)-len(pts):]
    require(all(abs(a-t/1e9)<=2e-6 for t,(a,b) in zip(pts,timing)),'state timestamp association')
    dt=max(abs(a-b) for a,b in timing);require(dt<=.02,'scan-end offset')
    previous=track(Path('prefix-private/local.txt'));common=sorted(set(previous)&set(local))
    require(len(common)>=.95*len(previous),'short source time-prefix coverage')
    rms=math.sqrt(sum(math.dist(local[t][:3],previous[t][:3])**2 for t in common)/len(common))
    require(rms<=r['max_prefix_position_rms_m'],'local prefix changed')
    import shutil
    (TAPE/'dense').mkdir()
    shutil.copyfile(CAP/'local.txt',TAPE/'local.txt')
    shutil.copyfile(CAP/'dense/packets.txt',TAPE/'dense/packets.txt')
    names=[l.split()[0] for l in (CAP/'dense/packets.txt').read_text().splitlines()]
    require(len(names)==len(set(names))==len(pts) and set(names)=={f.name for f in (CAP/'dense').glob('scan-*.pcd')},'packet files')
    hashes={}
    from support import pcd
    for name in names:
        require(re.fullmatch(r'scan-\d{4}\.pcd',name) is not None,'packet filename')
        f=CAP/'dense'/name;xyz=pcd(f);require(len(xyz)>=50 and np.isfinite(xyz).all(),'cloud payload')
        dst=TAPE/'dense'/name;shutil.copyfile(f,dst);hashes[name]=sha(dst);require(hashes[name]==sha(f),'cloud copy')
    byte_count=sum(f.stat().st_size for f in TAPE.rglob('*') if f.is_file())
    require(byte_count<=r['source_max_bytes'],'source artifact size budget')
    manifest=dict(experiment_id=r['experiment_id'],source_qualification_pass=True,local_pose_sha256=sha(TAPE/'local.txt'),imu_csv_sha256=sha(TAPE/'imu.csv'),packet_manifest_sha256=sha(TAPE/'dense/packets.txt'),cloud_sha256=hashes,imu_count=imu['imu_count'],local_count=len(local),dense_count=len(pts),start_lio_ns=str(lts[0]),end_lio_ns=str(lts[-1]),duration_s=duration,max_local_gap_s=max_gap,max_local_step_m=max_step,max_packet_gap_s=max_pktgap,max_state_scan_end_offset_s=dt,short_prefix_pairs=len(common),short_prefix_rms_m=rms,source_bytes=byte_count,imu=imu,delivery=deliveries,query_reference_read=False,gnss_replayed=False,hf_run=False,independent_accuracy=False,promotion=False)
    require(manifest['imu_csv_sha256']==imu['imu_csv_sha256'],'IMU tape mutated')
    write(TAPE/'source-manifest.json',manifest);write(OUT/'full-source-qualification.json',manifest)
    print(json.dumps({k:v for k,v in manifest.items() if k!='cloud_sha256'},indent=2),flush=True)

def main():
    a=argparse.ArgumentParser();a.add_argument('action',choices=['prepare','qualify']);x=a.parse_args();r=read(REQ)
    require(r['experiment_id']=='V2-P1-07-A2-C0-B3-C1' and not r['promotion'] and not r['hf_run'],'request guard')
    (prepare if x.action=='prepare' else qualify)(r)
if __name__=='__main__':main()
