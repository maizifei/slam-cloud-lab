"""New full 1x native mapping-mode input tape; no GNSS or map replay to frontend."""
import csv,json,sys,hashlib,math,sqlite3,statistics,struct,shutil,re
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent;V=U.parent
sys.path.insert(0,str(V/'runner'))
from native import check_input
from contracts import read,write
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
def parse_stamps(p):
    v=[]
    for line in p.read_text().splitlines():
        s,n=map(int,line.split());assert 0<=n<10**9;v.append(s*10**9+n)
    return v
def prep(seq,q,out,tape,view,store):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    import yaml
    a=read(q/'qualification.json');s=read(q/'source-lock.json');prior=read(q/'conversion.json')
    m=check_input(view);assert m['sequence']==seq
    # Private CAS contains the verified sidecar and audit-only survey; only the
    # sidecar measurement is copied to the non-runtime tape, never ground truth.
    root=store/m['contract_key'];b=read(root/'source-receipt.json');c=read(root/'conversion.json')
    assert b['raw_sha256']==s['source_sha256'] and b['raw_bytes']==s['source_bytes'] and b['revision']==s['source_revision']
    for k in ('written','invalid_lidar_count','imu_scale_to_si','gnss_unmatched'):assert c[k]==prior[k],k
    assert c['terminal_empty_audit']['interior_pass'] and c['imu_scale_to_si']==1.
    assert sha(view/'sensors/metadata.yaml')==a['metadata_sha256']
    assert sha(H/'mapping-frozen.yaml')=='4ea076838484e72e13ebd9d492860e7fd00a13a0aa14d7e8440fabfeb6c13e99'
    assert sha(H/'sensor-qos.yaml')=='76ae1e6b14e09a527e0c92cd933265d1d1c1afa498da04cd9b73680940891070'
    cal=read(view/'calibration.json');cfg=yaml.safe_load((H/'mapping-frozen.yaml').read_text());p=cfg['/**']['ros__parameters']
    assert p['lio.extrinsic.lidar_imu'][:3]==cal['t_imu_lidar_m'] and p['lio.extrinsic.lidar_imu'][3:]==cal['r_imu_lidar_row_major']
    assert not any(p[k] for k in ('lio.map.save_map','lio.relocation.update_map','lio.output.map','lio.output.dense','lio.output.robot'))
    # Relocation init is unused in mapping node; zero explicitly for a new site.
    p['lio.relocation.init_pose']=[0.]*6
    out.mkdir(parents=True,exist_ok=True);tape.mkdir(mode=0o700,exist_ok=False)
    (out/'mapping.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(H/'sensor-qos.yaml',out/'sensor_qos.yaml')
    side=root/'reference/rtk_quality_sidecar.txt';assert sha(side)==s['sidecar_sha256']
    shutil.copyfile(side,tape/'gnss_sidecar.txt');shutil.copyfile(view/'calibration.json',tape/'calibration.json')
    assert sha(root/'reference/control_points.csv')==s['reference_sha256'] # decoder audit only; no contents read here
    db=next((view/'sensors').glob('*.db3'));digest=m['files'][db.relative_to(view).as_posix()]
    rec={};types={'imu':('/livox/imu',Imu),'lidar':('/rtk/livox_lidar',CustomMsg)}
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as cn,(tape/'imu.csv').open('w',newline='') as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(('record_ns','header_ns','ax_mps2','ay_mps2','az_mps2','gx_radps','gy_radps','gz_radps'))
        for k,(topic,cls) in types.items():
            times=[];h=hashlib.sha256();norm=[];gyro=[]
            for t,raw in cn.execute('select messages.timestamp,messages.data from messages join topics on messages.topic_id=topics.id where topics.name=? order by messages.timestamp,messages.id',(topic,)):
                msg=deserialize_message(raw,cls);n=stamp(msg);times.append(n);h.update(struct.pack('<qQ',t,len(raw)));h.update(raw)
                if k=='imu':
                    a0=[msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z];g=[msg.angular_velocity.x,msg.angular_velocity.y,msg.angular_velocity.z]
                    assert all(math.isfinite(v) for v in a0+g)
                    if len(norm)<200:norm.append(math.sqrt(sum(v*v for v in a0)));gyro.append(math.sqrt(sum(v*v for v in g)))
                    w.writerow([t,n,*a0,*g])
            assert len(times)==a['counts'][0 if k=='lidar' else 1] and len(times)>0
            assert all(x<y if k=='imu' else x<=y for x,y in zip(times,times[1:]))
            (out/f'expected_{k}.stamps').write_text(''.join(f'{n//10**9} {n%10**9}\n' for n in times))
            rec[k]=dict(count=len(times),first_ns=times[0],last_ns=times[-1],max_gap_ns=max(y-x for x,y in zip(times,times[1:])),ordered_record_CDR_sha256=h.hexdigest())
            if k=='imu':
                rec[k].update(startup_accel_norm_median=statistics.median(norm),startup_accel_norm_std=statistics.pstdev(norm),startup_gyro_norm_median=statistics.median(gyro))
                assert 7<statistics.median(norm)<13 and statistics.pstdev(norm)<.3 and statistics.median(gyro)<.1
    write(out/'input-receipt.json',dict(sequence=seq,role='source_only_map' if seq.endswith('1') else 'query_only',raw_source=b,normalized_db_sha256=digest,prior_Q_normalized_db_sha256=a['normalized_db_sha256'],normalized_db_byte_equal=digest==a['normalized_db_sha256'],historical_counts_and_metadata_equal=True,delivery_expected=rec,mapping_config_sha256=sha(out/'mapping.yaml'),imu_csv_sha256=sha(tape/'imu.csv'),gnss_sidecar_sha256=sha(tape/'gnss_sidecar.txt'),calibration_sha256=sha(tape/'calibration.json'),terminal_empty_count=c['invalid_lidar_count'],reference_in_decoder_terminal_audit_only=seq.endswith('2'),reference_excluded_from_runtime=True,promotion=False))
def track(p,packet=False):
    rows={}
    for line in p.read_text().splitlines():
        a=line.split();a=a[1:] if packet else a;t=int(a[0]);v=list(map(float,a[1:]))
        assert len(v)==7 and all(map(math.isfinite,v)) and abs(math.sqrt(sum(x*x for x in v[3:]))-1)<.002
        assert not rows or t>next(reversed(rows));rows[t]=v
    return rows
def qualify(seq,out,tape,cap,view):
    import numpy as np
    m=read(out/'input-receipt.json');assert m['sequence']==seq;check_input(view)
    assert sha(out/'mapping.yaml')==m['mapping_config_sha256']
    assert sha(tape/'imu.csv')==m['imu_csv_sha256'] and sha(tape/'gnss_sidecar.txt')==m['gnss_sidecar_sha256']
    delivery={}
    for k in ('imu','lidar'):
        a,b=[parse_stamps(p) for p in (out/f'expected_{k}.stamps',cap/f'{k}.stamps')]
        assert a==b and len(a)==m['delivery_expected'][k]['count'],(k,len(a),len(b))
        delivery[k]=dict(exact_ordered_match=True,count=len(a),sha256=sha(cap/f'{k}.stamps'))
    graph=read(cap/'qualification.json');assert graph['qualification_pass'] and all(any(x['name']=='super_lio' and x['reliability']=='1' for x in graph['sensor_subscriptions'][t]) for t in ('/livox/imu','/rtk/livox_lidar'))
    loc=track(cap/'local.txt');dense=track(cap/'dense/packets.txt',True);ds=track(cap/'packets.txt',True)
    assert len(loc)>=.95*delivery['lidar']['count'] and len(dense)>=.095*delivery['lidar']['count']
    assert all(t in loc and max(abs(x-y) for x,y in zip(v,loc[t]))<=1e-7 for t,v in dense.items())
    assert set(ds)==set(dense) and all(ds[t]==dense[t] for t in ds)
    t=list(loc);p=list(dense);e=m['delivery_expected']
    duration=(t[-1]-t[0])/1e9;source_duration=(min(e['imu']['last_ns'],e['lidar']['last_ns'])-max(e['imu']['first_ns'],e['lidar']['first_ns']))/1e9
    gap=max(np.diff(t))/1e9;pgap=max(np.diff(p))/1e9;step=max(math.dist(a[:3],b[:3]) for a,b in zip(loc.values(),list(loc.values())[1:]))
    assert duration>=.95*source_duration and min(e['imu']['last_ns'],e['lidar']['last_ns'])-t[-1]<3*10**9
    assert e['imu']['first_ns']<t[0] and gap<=1 and pgap<=3 and step<=2,(gap,pgap,step)
    timing=[(float(a),float(b)) for a,b in re.findall(r'MAP_SPLIT_PACKET state_stamp=([\d.]+) scan_end=([\d.]+) points=\d+', (cap/'lio.log').read_text(errors='replace'))]
    assert len(timing) in (len(p),len(p)+1);timing=timing[-len(p):]
    assert all(abs(a-n/1e9)<=2e-6 for n,(a,b) in zip(p,timing));offset=max(abs(a-b) for a,b in timing);assert offset<=.02
    # Copy compact, atomic deskewed scan-end IMU cloud/pose tape.
    shutil.copyfile(cap/'local.txt',tape/'local.txt');shutil.copytree(cap/'dense',tape/'dense')
    names=[l.split()[0] for l in (tape/'dense/packets.txt').read_text().splitlines()]
    assert len(names)==len(set(names))==len(dense) and set(names)=={f.name for f in (tape/'dense').glob('scan-*.pcd')}
    assert all(re.fullmatch(r'scan-\d{4}\.pcd',k) for k in names)
    from geom_assets import pcd
    for k in names:assert len(pcd(tape/'dense'/k))>=50
    files={f.relative_to(tape).as_posix():sha(f) for f in sorted(tape.rglob('*')) if f.is_file()}
    assert sum(f.stat().st_size for f in tape.rglob('*') if f.is_file())<=2*1024**3
    report=dict(stage='Map-4S-Stadtgarten-native-source',sequence=seq,role=m['role'],source_qualification_pass=True,input=m,delivery=delivery,local_count=len(loc),dense_count=len(dense),duration_s=duration,source_duration_s=source_duration,max_local_gap_s=float(gap),max_packet_gap_s=float(pgap),max_local_step_m=step,max_state_scan_end_offset_s=offset,files=files,gnss_replayed=False,prior_map_available_to_frontend=False,query_reference_runtime=False,HF_run=False,formal_accuracy=False,promotion=False)
    write(tape/'source-manifest.json',report);write(out/'report.json',report)
if __name__=='__main__':
    mode,seq,*a=sys.argv[1:]
    (prep if mode=='prepare' else qualify)(seq,*map(Path,a))
