"""Native offline MOLA fixed-seed point-map diagnostic. No evaluator inputs."""
import csv,hashlib,json,math,os,sqlite3,subprocess,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rosbag2_py as rb
from rclpy.serialization import deserialize_message,serialize_message
from sensor_msgs.msg import Imu, PointCloud2
from e06_b1_r1_s1 import cloud, ns
from e06_b2d_geometry import sha,write,snapshot
from e06_b2e2a_seed import maybe_seed
from e06_b2e2b_gap import Gap
from e06_b2e3a_mask import Mask,STAGE as MASK_STAGE
from e06_b2e3b_replay import admit_native,attest

MANIFEST={'D03':'f5592c5fd01eb7326ddeab134ed389e867ed5d14ae046b06836a913da668cfd3','D04':'b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'}
BINARY='baf96ef4098cee402557a9d32009d6afbca700246526a3cd468eb19892f70ed5'
def main(ds,runtime,maps,out,work):
    out.mkdir(exist_ok=True);work.mkdir(exist_ok=True)
    profile=os.environ.get('E06_MOLA_TIME_PROFILE','original')
    assert profile in ('original','header')
    header_mode=profile=='header'
    assert {p.name for p in runtime.iterdir()}=={'map.pcd','tape.sqlite','seed.json','manifest.json'}
    full=os.environ.get('E06_LONG_PROFILE','')
    if full:
        assert full=='FULL_CATALOG' and not any(os.environ.get(k) for k in ('E06_SEED_PROFILE','E06_SCAN_GAP_PROFILE','E06_SCAN_MASK_PROFILE','E06_MAP_PROFILE'))
        from e06_b2e5b_runtime import verify_runtime
        verify_runtime(ds,runtime)
    else:assert sha(runtime/'manifest.json')==MANIFEST[ds]
    m=json.loads((runtime/'manifest.json').read_text());seed=json.loads((runtime/'seed.json').read_text())
    for name,key in [('map.pcd','map_sha256'),('seed.json','seed_sha256'),('tape.sqlite','tape_sha256')]:
        assert sha(runtime/name)==m[key]
    seed,intervention=maybe_seed(seed,runtime/'seed.json',out)
    gap=Gap(ds,seed['stamp_ns'],out)
    mask=Mask(ds,seed['stamp_ns'],out)
    src_map=maps/'native/map.mm'
    frozen,map_variant=admit_native(ds,'S4',runtime,maps/'native',out)
    if frozen is None:
        frozen=json.loads((Path(__file__).parent/'evidence/e06/B2-D1/summary.json').read_text())['maps']['S4-'+ds]
        assert frozen['geometry_pass'] and frozen['source_map_sha256']==m['map_sha256']
    assert snapshot(maps/'native')==frozen['native_files']
    exe=Path('/opt/ros/jazzy/bin/mola-lidar-odometry-cli');assert sha(exe)==BINARY
    assert seed['frame']=='map' and seed['base_frame']=='livox_frame'
    share=Path('/opt/ros/jazzy/share/mola_lidar_odometry')
    pipe=share/'pipelines/lidar3d-icp.yaml'
    state=share/'state-estimator-params/state-estimation-simple.yaml'
    assert pipe.is_file() and state.is_file(),(pipe,state)
    lock={str(p.relative_to(share)):sha(p) for p in sorted(share.rglob('*.yaml'))}
    write(out/'installed-config-lock.json',lock)
    (out/'pipeline.yaml').write_text(pipe.read_text())
    (out/'state-estimator.yaml').write_text(state.read_text())
    r=dict(stage='E06-B2-D2-A-R1-S4' if header_mode else 'E06-B2-D2-A-S4',time_profile=profile,dataset=ds,diagnostic_only=True,formal_accuracy=False,promotion=False,
           source_manifest_sha256=sha(runtime/'manifest.json'),source_map_sha256=m['map_sha256'],
           native_map_sha256=sha(src_map),seed_sha256=m['seed_sha256'],seed_stamp_ns=seed['stamp_ns'],
           native_binary_sha256=sha(exe),pipeline_sha256=sha(pipe),state_config_sha256=sha(state),
           reference_access=False,complete=False,mode='offline point-to-point fixed-pose map localization with IMU feed; linear deskew; not certified LIO',
           seed_policy='constructor fixed SE3 at first post-seed cloud; never replay earlier scans',
           imu_acc_scale=9.80665,imu_gyro_scale=1.0,nominal_T_lidar_imu_translation_m=[.011,.02329,-.04412])
    if full:r.update(stage='E06-B2-E5-B-S4',catalog_sha256=m['catalog_sha256'],rank_allowed=False)
    if intervention is not None:r.update(stage='E06-B2-E2-A-S4',seed_intervention=intervention)
    attest(r,'S4',map_variant);write(out/'receipt.json',r)
    bag=work/'input'
    writer=rb.SequentialWriter()
    writer.open(rb.StorageOptions(uri=str(bag),storage_id='mcap'),rb.ConverterOptions('cdr','cdr'))
    topics={'/benchmark/points':'sensor_msgs/msg/PointCloud2','/benchmark/imu':'sensor_msgs/msg/Imu'}
    for topic,typ in topics.items():
        try:
            metadata=rb.TopicMetadata(id=0,name=topic,type=typ,serialization_format='cdr')
        except TypeError:
            metadata=rb.TopicMetadata(name=topic,type=typ,serialization_format='cdr')
        writer.create_topic(metadata)
    sends=[];point_times=[];counts={k:0 for k in topics};inventory=hashlib.sha256()
    with sqlite3.connect((runtime/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as db:
        db.execute('PRAGMA trusted_schema=OFF')
        rows=db.execute('SELECT topic,stamp_ns,bag_ns,data FROM packets WHERE topic IN (?,?) AND stamp_ns>=? AND bag_ns>=? ORDER BY seq',
                        (m['s1_cloud_topic'],'/livox/imu',seed['stamp_ns'],seed['bag_ns']))
        for topic,stamp,arrival,data in rows:
            if gap.observe(topic==m['s1_cloud_topic'],stamp,arrival,data):continue
            if topic==m['s1_cloud_topic']:
                name='/benchmark/points'
                if ds=='D03':
                    msg=cloud(data);assert ns(msg.header.stamp)==stamp
                    if header_mode:
                        # Same uint32 nanosecond bytes; native MOLA recognizes 't'.
                        field=next(f for f in msg.fields if f.name=='offset_time')
                        assert field.datatype==6 and field.count==1
                        field.name='t'
                    payload=serialize_message(msg)
                else:
                    msg=deserialize_message(data,PointCloud2);assert ns(msg.header.stamp)==stamp and msg.header.frame_id=='livox_frame'
                    payload=data
                    if mask.active:
                        msg,changed=mask.process(msg,stamp,arrival,data)
                        if changed:payload=serialize_message(msg)
                if header_mode:
                    field=next(f for f in msg.fields if f.name=='t')
                    assert field.datatype==6 and field.count==1 and not msg.is_bigendian
                    dtype=np.dtype({'names':['t'],'formats':['<u4'],'offsets':[field.offset],'itemsize':msg.point_step})
                    assert msg.row_step==msg.width*msg.point_step
                    arr=np.frombuffer(msg.data,dtype=dtype,count=msg.width*msg.height)['t']
                    assert len(arr)>0 and int(arr.max())<1_000_000_000
                    point_times.append((stamp,int(arr.min()),int(arr.max()),len(arr)))
                sends.append((stamp,arrival))
            else:
                name='/benchmark/imu'
                mask.observe_imu(stamp,arrival,data)
                msg=deserialize_message(data,Imu);assert ns(msg.header.stamp)==stamp
                for axis in ('x','y','z'):
                    setattr(msg.linear_acceleration,axis,getattr(msg.linear_acceleration,axis)*9.80665)
                if msg.linear_acceleration_covariance[0]>=0:
                    msg.linear_acceleration_covariance=[x*9.80665**2 for x in msg.linear_acceleration_covariance]
                payload=serialize_message(msg)
            writer.write(name,payload,arrival);counts[name]+=1
            inventory.update(f'{name}:{stamp}:{arrival}\n'.encode());inventory.update(hashlib.sha256(payload).digest())
    del writer
    assert sends and sends[0][0]==seed['stamp_ns'] and counts['/benchmark/imu']>0
    with (out/'cloud-inventory.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['stamp_ns','bag_ns']);w.writerows(sends)
    if header_mode:
        with (out/'point-times.csv').open('w') as f:
            w=csv.writer(f);w.writerow(['stamp_ns','min_offset_ns','max_offset_ns','points']);w.writerows(point_times)
        r.update(point_time_field='t',point_time_encoding='uint32 ns',point_times_sha256=sha(out/'point-times.csv'),
                 original_data_reencoded_only_for_D03_field_alias=not mask.active,
                 deskew_reference='header; native TimestampAdjustMethod::None')
    r.update(input_counts=counts,bag_stream_sha256=inventory.hexdigest(),cloud_inventory_sha256=sha(out/'cloud-inventory.csv'))
    if gap.active:r.update(stage=gap.stage+'-S4',scan_gap=gap.finish())
    if mask.active:r.update(stage=MASK_STAGE+'-S4',scan_mask=mask.finish())
    attest(r,'S4',map_variant);write(out/'receipt.json',r)
    pose=seed['pose_xyzw'];angles=Rotation.from_quat(pose[3:]).as_euler('ZYX',degrees=True)
    env=dict(os.environ)
    config={
      'MOLA_LOAD_MM':str(src_map.resolve()),'MOLA_MAPPING_ENABLED':'false',
      'MOLA_LOCALMAP_LAYER_NAME':'raw','MOLA_GENERATE_SIMPLEMAP':'false','MOLA_PUBLISH_LOCAL_MAP':'false',
      'MOLA_LO_INITIAL_LOCALIZATION_METHOD':'InitLocalization::FixedPose',
      'MOLA_INITIAL_X':str(pose[0]),'MOLA_INITIAL_Y':str(pose[1]),'MOLA_INITIAL_Z':str(pose[2]),
      'MOLA_INITIAL_YAW':str(angles[0]),'MOLA_INITIAL_PITCH':str(angles[1]),'MOLA_INITIAL_ROLL':str(angles[2]),
      'MOLA_IMU_MAP_GRAVITY':'false','MOLA_IMU_MAP_GRAVITY_RELEVEL':'false',
      'MOLA_LO_INITIAL_IMU_CHECK_SECONDS':'0','MOLA_LO_INITIAL_IMU_USE_ORIENTATION':'false',
      'MOLA_DESKEW_METHOD':'MotionCompensationMethod::Linear',
      'MOLA_USE_FIXED_LIDAR_POSE':'true','LIDAR_POSE_X':'0','LIDAR_POSE_Y':'0','LIDAR_POSE_Z':'0',
      'MOLA_USE_FIXED_IMU_POSE':'true','IMU_POSE_X':'.011','IMU_POSE_Y':'.02329','IMU_POSE_Z':'-.04412',
      'IMU_POSE_YAW':'0','IMU_POSE_PITCH':'0','IMU_POSE_ROLL':'0',
      'MOLA_MAX_THREADS':'2','MOLA_GNSS_TOPIC':'/not_present'
    }
    if header_mode:
        block=share/'pipelines/blocks/observations-common.yaml'
        assert 'MOLA_SCAN_POINT_STAMPS_ADJUST_METHOD' in block.read_text(), 'installed release lacks explicit timestamp method override'
        config['MOLA_SCAN_POINT_STAMPS_ADJUST_METHOD']='TimestampAdjustMethod::None'
        config['MOLA_IGNORE_NO_POINT_STAMPS']='false'
        (out/'observations-common.yaml').write_text(block.read_text())
    env.update(config);write(out/'environment.json',config)
    # No GT, no external LIO, no alignment; native registered TUM output only.
    cmd=['/usr/bin/time','-v','-o',str(out/'native-time.txt'),str(exe),'-c',str(pipe),
         '--state-estimator','StateEstimationSimple','--state-estimator-param-file',str(state),
         '--input-rosbag2',str(bag),'--lidar-sensor-label','/benchmark/points',
         '--imu-sensor-label','/benchmark/imu','--base-link-frame-id','livox_frame',
         '--output-tum-path',str(out/'native-tum.txt'),'--progress-bar-period','5']
    write(out/'command.json',cmd)
    src_map.chmod(0o444)
    with (out/'native.log').open('w') as log:
        cp=subprocess.run(cmd,env=env,cwd=work,stdout=log,stderr=subprocess.STDOUT,timeout=1200 if full else 600)
    r.update(returncode=cp.returncode,map_unchanged=snapshot(maps/'native')==frozen['native_files'])
    native=out/'native-tum.txt'
    r['native_rows']=sum(1 for line in native.read_text().splitlines() if line.strip() and not line.lstrip().startswith('#')) if native.exists() else 0
    r['complete']=cp.returncode==0 and r['map_unchanged'] and r['native_rows']>1
    if native.exists():r['native_tum_sha256']=sha(native)
    attest(r,'S4',map_variant);write(out/'receipt.json',r)
    assert r['complete'],'native replay not qualified; retain receipts'
if __name__=='__main__':
    main(sys.argv[1],*map(Path,sys.argv[2:]))

