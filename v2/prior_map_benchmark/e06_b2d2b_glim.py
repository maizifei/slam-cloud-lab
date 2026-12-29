"""Run pinned GLIM native offline replay using upstream converter on the frozen tape."""
import csv,hashlib,json,os,resource,shutil,sqlite3,struct,subprocess,sys,time
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from scipy.spatial.transform import Rotation
from rosbags.typesys import Stores,get_typestore
from e06_b2d_geometry import sha,write,snapshot
from e06_b2e2a_seed import maybe_seed
from e06_b2e2b_gap import Gap
from e06_b2e3a_mask import Mask,STAGE as MASK_STAGE
from e06_b2e3b_replay import admit_native,attest
MANIFEST={'D03':'f5592c5fd01eb7326ddeab134ed389e867ed5d14ae046b06836a913da668cfd3','D04':'b3ba74b6ac22ba9d558cef2dcf1d1930ab687706612f1abae41490c880479845'}
EXE_SHA='ce10ccd1b58d62d00027b5ce423d6ea1b935fcc789513d11575c35d9ab8011bb'
TLI=np.array([.011,.02329,-.04412])
def ns(st):return int(st.sec)*10**9+int(st.nanosec)
def custom(data,stamp):
    # Identical D03 CustomMsg CDR layout verified in B1-R1. Only converter fields
    # are packed, keeping the exact F32 XYZ, reflectivity and uint32 relative ns.
    assert data[:2]==b'\x00\x01'
    sec,nsec,ls=struct.unpack_from('<iII',data,4)
    assert sec*10**9+nsec==stamp and 0<ls<1024
    h=4+((12+ls+7)//8)*8
    tb,n,_,count=struct.unpack_from('<QIII',data,h)
    assert tb==stamp and n==count and n>0 and 20*n-1<=len(data)-h-20<=20*n+4
    raw=np.ndarray(n,dtype=np.dtype([('dt','<u4'),('xyz','<f4',(3,)),('reflectivity','u1')]),buffer=data,offset=h+20,strides=(20,))
    dst=np.zeros(n,dtype=np.dtype({'names':['xyz','intensity','t'],'formats':[('<f4',(3,)),'<f4','<u4'],'offsets':[0,12,16],'itemsize':20}))
    dst['xyz']=raw['xyz'];dst['intensity']=raw['reflectivity'];dst['t']=raw['dt']
    assert np.array_equal(dst['xyz'].view('<u4'),raw['xyz'].copy().view('<u4')) and np.array_equal(dst['t'],raw['dt'])
    fields=[NS(name=k,offset=o,datatype=d,count=1) for k,o,d in [('x',0,7),('y',4,7),('z',8,7),('intensity',12,7),('t',16,6)]]
    return NS(header=NS(stamp=NS(sec=sec,nanosec=nsec),frame_id='livox_frame'),height=1,width=n,
              fields=fields,is_bigendian=False,point_step=20,row_step=20*n,data=np.frombuffer(dst.tobytes(),dtype=np.uint8))

def main(ds):
    rt=Path('/runtime');mp=Path('/native');ev=Path('/evidence');w=Path('/work')
    src=Path('/ws/src/glim_localization');install=Path('/ws/build/install/glim_localization')
    assert {p.name for p in rt.iterdir()}=={'map.pcd','tape.sqlite','manifest.json','seed.json'}
    full=os.environ.get('E06_LONG_PROFILE','')
    if full:
        assert full=='FULL_CATALOG' and not any(os.environ.get(k) for k in ('E06_SEED_PROFILE','E06_SCAN_GAP_PROFILE','E06_SCAN_MASK_PROFILE','E06_MAP_PROFILE'))
        from e06_b2e5b_runtime import verify_runtime
        verify_runtime(ds,rt)
    else:assert sha(rt/'manifest.json')==MANIFEST[ds]
    m=json.loads((rt/'manifest.json').read_text());s=json.loads((rt/'seed.json').read_text())
    for f,k in [('map.pcd','map_sha256'),('tape.sqlite','tape_sha256'),('seed.json','seed_sha256')]:
        assert sha(rt/f)==m[k]
    s,intervention=maybe_seed(s,rt/'seed.json',ev)
    gap=Gap(ds,s['stamp_ns'],ev)
    mask=Mask(ds,s['stamp_ns'],ev)
    lock,map_variant=admit_native(ds,'S5',rt,mp,ev)
    if lock is None:
        lock=json.loads((Path(__file__).parent/'evidence/e06/B2-D1-R1-D2-A/summary.json').read_text())['glim_geometry'][ds]
        assert lock['geometry_pass'] and lock['source_sha256']==m['map_sha256']
    assert snapshot(mp)==lock['native_files']
    exe=install/'lib/glim_localization/glim_localization_replay'
    assert sha(exe)==EXE_SHA and s['frame']=='map' and s['base_frame']=='livox_frame'
    cfg=w/'config';shutil.copytree(install/'share/glim_localization/config',cfg)
    sensors=cfg/'config_sensors.json';doc=json.loads('\n'.join(l for l in sensors.read_text().splitlines() if not l.lstrip().startswith('//')))
    doc['sensors']['T_lidar_imu']=[*TLI.tolist(),0,0,0,1];write(sensors,doc)
    # Frozen native defaults, no GT, no yaw search or tuning. Record all config files.
    vals=s['pose_xyzw'];rot=Rotation.from_quat(vals[3:]);p=np.asarray(vals[:3])+rot.apply(TLI)
    seed=[*p.tolist(),*vals[3:]]
    r=dict(stage='E06-B2-D2-B-S5',dataset=ds,formal_accuracy=False,promotion=False,reference_access=False,
      native_binary_sha256=sha(exe),source_manifest_sha256=sha(rt/'manifest.json'),native_map_files=lock['native_files'],
      source_map_sha256=m['map_sha256'],seed_sha256=m['seed_sha256'],seed_stamp_ns=s['stamp_ns'],
      init_pose_world_imu=seed,nominal_T_lidar_imu=[*TLI.tolist(),0,0,0,1],
      converter_sha256=sha(src/'scripts/bag_to_replay.py'),complete=False,
      native_pose_semantics='T_world_imu at normalized first-point stamp; native replay, not online or formal accuracy')
    if full:r.update(stage='E06-B2-E5-C-S5',catalog_sha256=m['catalog_sha256'],rank_allowed=False)
    if intervention is not None:r.update(stage='E06-B2-E2-A-S5',seed_intervention=intervention)
    attest(r,'S5',map_variant);write(ev/'receipt.json',r);shutil.copytree(cfg,ev/'config')
    sys.path.insert(0,str(src/'scripts'))
    from bag_to_replay import Converter,parse_args,decode_cloud
    dsout=w/'dataset';(dsout/'points').mkdir(parents=True)
    args=parse_args(['frozen-tape','--out',str(dsout),'--time-field','t','--time-mode','relative','--time-scale','1e-9','--acc-scale','9.80665'])
    args.wheel_odom_time_offset=0.;args.wheel_odom_child_frame='base_link'
    conv=Converter(args);store=get_typestore(Stores.ROS2_JAZZY);inventory=[];imu=0
    db=sqlite3.connect((rt/'tape.sqlite').resolve().as_uri()+'?mode=ro&immutable=1',uri=True);db.execute('PRAGMA trusted_schema=OFF')
    for topic,stamp,arrival,data in db.execute("SELECT topic,stamp_ns,bag_ns,data FROM packets WHERE topic IN (?,?) ORDER BY seq",(m['s1_cloud_topic'],'/livox/imu')):
        if topic=='/livox/imu':
            gap.observe(False,stamp,arrival,data);mask.observe_imu(stamp,arrival,data)
            msg=store.deserialize_cdr(data,'sensor_msgs/msg/Imu');assert ns(msg.header.stamp)==stamp
            conv.add_imu(msg);imu+=1
        elif stamp>=s['stamp_ns'] and arrival>=s['bag_ns']:
            if gap.observe(True,stamp,arrival,data):continue
            msg=custom(data,stamp) if ds=='D03' else store.deserialize_cdr(data,'sensor_msgs/msg/PointCloud2')
            assert ns(msg.header.stamp)==stamp and msg.header.frame_id=='livox_frame'
            if mask.active:msg,_=mask.process(msg,stamp,arrival,data)
            xyz,t,intensity,field=decode_cloud(msg,'t','intensity')
            assert field.datatype==6 and np.isfinite(t).all() and t.min()>=0 and t.max()<1e9
            keep=np.isfinite(xyz).all(1)&np.isfinite(t)
            if intensity is not None:keep&=np.isfinite(intensity)
            assert keep.any()
            normalized=stamp+int(round(float(t[keep].min()*1e-9)*1e9))
            before=conv.counts['frames_written'];conv.add_frame(msg)
            assert conv.counts['frames_written']==before+1 and normalized in conv.frame_stamps
            file=dsout/'points'/f'{normalized:019d}.bin';assert file.is_file()
            inventory.append([stamp,arrival,normalized,int(t.min()),int(t.max()),len(t),int(keep.sum()),sha(file)])
    db.close()
    assert inventory and inventory[0][0]==s['stamp_ns'] and imu==m['counts']['/livox/imu']
    assert len(inventory)==len(conv.frame_stamps) and sorted(conv.frame_stamps)==[x[2] for x in inventory]
    acc_scale,nimu,median=conv.write_imu()
    meta=dict(format='glim_localization_replay',version=1,stamp_definition='first_point',per_point_time=True,
              num_frames=len(inventory),num_imu=nimu,conversion=dict(source='frozen B1 tape + unchanged upstream Converter',time_field=conv.settings.describe(),acc_scale=acc_scale,
              imu_median_acc_norm_before_scale=median,excluded=conv.counts))
    write(dsout/'meta.json',meta);write(ev/'conversion-meta.json',meta)
    with (ev/'cloud-inventory.csv').open('w') as f:
        c=csv.writer(f);c.writerow(['stamp_ns','bag_ns','normalized_ns','min_offset_ns','max_offset_ns','raw_points','converted_points','bin_sha256']);c.writerows(inventory)
    r.update(cloud_inventory_sha256=sha(ev/'cloud-inventory.csv'),num_frames=len(inventory),imu_rows_raw=imu,num_imu=nimu,
             seed_to_first_point_offset_ns=inventory[0][2]-s['stamp_ns'],meta_sha256=sha(dsout/'meta.json'),imu_sha256=sha(dsout/'imu.csv'))
    if gap.active:r.update(stage=gap.stage+'-S5',scan_gap=gap.finish())
    if mask.active:r.update(stage=MASK_STAGE+'-S5',scan_mask=mask.finish())
    attest(r,'S5',map_variant);write(ev/'receipt.json',r)
    native=ev/'native';native.mkdir()
    cmd=[str(exe),'--data',str(dsout),'--config',str(cfg),'--map',str(mp),'--out',str(native),
         '--init-pose',*map(str,seed),'--init-stamp',f"{s['stamp_ns']//10**9}.{s['stamp_ns']%10**9:09d}",
         '--on-imu-gap','abort']
    write(ev/'command.json',cmd)
    start=time.monotonic()
    with (ev/'native.log').open('w') as log:
        try:cp=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT,timeout=1800 if full else 900)
        except subprocess.TimeoutExpired:
            if not full:raise
            cp=NS(returncode=124)
    u=resource.getrusage(resource.RUSAGE_CHILDREN)
    r.update(returncode=cp.returncode,wall_s=time.monotonic()-start,user_cpu_s=u.ru_utime,system_cpu_s=u.ru_stime,peak_rss_kib=u.ru_maxrss,
             map_unchanged=snapshot(mp)==lock['native_files'])
    for name in ('traj_localization.txt','frames.csv','summary.json'):
        if (native/name).is_file(): r[name+'_sha256']=sha(native/name)
    r['complete']=cp.returncode==0 and r['map_unchanged'] and (native/'traj_localization.txt').is_file()
    attest(r,'S5',map_variant);write(ev/'receipt.json',r)
    assert r['complete'],'native GLIM returned non-success; retain partial outputs'
if __name__=='__main__':main(sys.argv[1])

