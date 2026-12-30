"""Read-only online ROS native interface probe: no scans, no scoring, no claims of tracking."""
import hashlib,json,os,re,shutil,signal,subprocess,sys,time
from pathlib import Path
LOCK_SHA='a329c1507494b3d8713ac334cae89108fb71304db612b1ed773595caf3ba6802'
MOLA_CLI='baf96ef4098cee402557a9d32009d6afbca700246526a3cd468eb19892f70ed5'
STAGE='E06-B2-E4-B2-R1'
TLI=[.011,.02329,-.04412,0,0,0,1]
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):return json.loads(p.read_text())
def write(p,r):p.write_text(json.dumps(r,indent=2,allow_nan=False)+'\n')
def config_read(p):return json.loads('\n'.join(l for l in p.read_text().splitlines() if not l.lstrip().startswith('//')))
def snapshot(p):
    return {str(f.relative_to(p)):dict(bytes=f.stat().st_size,sha256=sha(f)) for f in sorted(p.rglob('*')) if f.is_file()}
def run(cmd,out,name,timeout=20):
    try:
        q=subprocess.run(cmd,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=timeout)
        rc=q.returncode;msg=q.stdout
    except subprocess.TimeoutExpired as exc:
        rc=124;msg=(exc.stdout or b'');msg=msg.decode(errors='replace') if isinstance(msg,bytes) else msg
    (out/name).write_text(msg or '')
    return rc,msg or ''
def graph(out,p):
    rc,topics=run(['ros2','topic','list','-t'],out,'topics.txt')
    _,nodes=run(['ros2','node','list'],out,'nodes.txt')
    for label,topic in [('points','/benchmark/points'),('imu','/benchmark/imu')]:
        _,info=run(['ros2','topic','info','-v',topic],out,label+'-qos.txt')
    points=(out/'points-qos.txt').read_text();imu=(out/'imu-qos.txt').read_text()
    def has_sub(x):return bool(re.search(r'Subscription count:\s*[1-9][0-9]*',x))
    return dict(topic_list_ok=rc==0,points_subscriber=has_sub(points),imu_subscriber=has_sub(imu),topics=topics.splitlines(),nodes=nodes.splitlines(),process_alive=p.poll() is None)
def launch_args(text):return set(re.findall(r"^\s*'([^']+)'\s*:",text,re.M))
def stop(p):
    if p and p.poll() is None:
        os.killpg(p.pid,signal.SIGINT)
        try:p.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=10)
def main(method,mapdir,out,work,old=None):
    assert method in ('S4','S5');out.mkdir(parents=True,exist_ok=True);work.mkdir(parents=True,exist_ok=True)
    lp=Path(__file__).parent/'evidence/e06/B2-E3-B2/native-maps-lock.json';assert sha(lp)==LOCK_SHA
    lock=read(lp)['maps'][method]['FULL'];assert lock['geometry_pass'] and snapshot(mapdir)==lock['native_files']
    r=dict(stage=STAGE,method=method,dataset='D04',profile='FULL',native_map_lock_sha256=LOCK_SHA,
           source_map_sha256=lock['map_variant']['source_map_sha256'],map_before=lock['native_files'],
           configured=False,active=False,online_interface_ready=False,no_sensor_published=True,reference_access=False,
           formal_accuracy=False,promotion=False,rank_allowed=False,qualification='online interface only; no tracking, accuracy, or latency claim')
    env=dict(os.environ);env['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
    p=None;log=None
    try:
        if method=='S4':
            exe=Path('/opt/ros/jazzy/bin/mola-lidar-odometry-cli');assert sha(exe)==MOLA_CLI
            # Discover installed launch files, not a guessed package-relative path.
            share=Path('/opt/ros/jazzy/share')
            candidates=[f for pkg in sorted(share.glob('mola*')) for f in sorted(pkg.rglob('*.py')) if f.is_file() and ('launch' in f.name or 'launch' in f.relative_to(pkg).parts[:-1])]
            (out/'installed-launch-inventory.txt').write_text('\n'.join(map(str,candidates))+'\n')
            required={'lidar_topic_name','imu_topic_name','mola_tf_base_link','mola_initial_map_mm_file','start_mapping_enabled','initial_pose','use_sim_time','use_mola_gui','use_rviz','publish_localization_following_rep105','use_state_estimator'}
            valid=[];receipts=[]
            for i,lf in enumerate(candidates):
                pkg=lf.relative_to(share).parts[0]
                rc,txt=run(['ros2','launch',pkg,lf.name,'--show-args'],out,f'candidate-{i}-args.txt',30)
                args=launch_args(txt);receipts.append(dict(path=str(lf),package=pkg,returncode=rc,args=sorted(args),missing=sorted(required-args),sha256=sha(lf)))
                if rc==0 and required<=args:valid.append((pkg,lf,args))
            r.update(launch_inventory=receipts,offline_cli_sha256=sha(exe))
            if len(valid)>1:
                preferred=[v for v in valid if v[1].name=='ros2-lidar-odometry.launch.py']
                if len(preferred)==1:valid=preferred
            if len(valid)!=1:
                r['blocker']=f'exactly one compatible installed static-map launch required; found {len(valid)}';return
            pkg,lf,args=valid[0];rc=0
            shutil.copyfile(lf,out/'installed-launch.py')
            r.update(launch_args=sorted(args),installed_launch_sha256=sha(lf),launch_package=pkg,launch_file=lf.name)
            oe=read(old);assert oe['MOLA_MAPPING_ENABLED']=='false'
            env.update(oe);env['MOLA_LOAD_MM']=str((mapdir/'map.mm').resolve())
            (mapdir/'map.mm').chmod(0o444)
            pose=[float(oe['MOLA_INITIAL_'+x]) for x in ('X','Y','Z','YAW','PITCH','ROLL')]
            opts={'lidar_topic_name':'/benchmark/points','imu_topic_name':'/benchmark/imu','mola_tf_base_link':'livox_frame',
                  'mola_initial_map_mm_file':env['MOLA_LOAD_MM'],'start_mapping_enabled':'False','initial_pose':json.dumps(pose),
                  'use_sim_time':'true','use_mola_gui':'False','use_rviz':'False','publish_localization_following_rep105':'False',
                  'use_state_estimator':'False'}
            if 'use_imu_for_lio' in args:opts['use_imu_for_lio']='False'
            # Require explicit static-map and headless launch semantics; if release differs, leave it blocked.
            if rc!=0 or not set(opts)<=args:
                r['blocker']='installed release launch argument contract differs'
                r['missing_launch_args']=sorted(set(opts)-args);return
            r['launch_overrides']=opts
            # CUDA/GUI/mapper not started; only discover actual graph.
            cmd=['ros2','launch',pkg,lf.name]+[f'{k}:={v}' for k,v in opts.items()]
        else:
            share=Path('/ws/build/install/glim_localization_ros2/share/glim_localization_ros2')
            cfg=work/'config';shutil.copytree(share/'config',cfg)
            sp=cfg/'r1/config_sensors.json';sensor=config_read(sp);sensor['sensors']['T_lidar_imu']=TLI;write(sp,sensor)
            rp=cfg/'r2/config_ros.json';doc=config_read(rp);doc['glim_ros'].update(imu_topic='/benchmark/imu',points_topic='/benchmark/points',acc_scale=9.80665,ang_scale=1.0,
                imu_qos={'profile':'sensor_data','reliability':'reliable','depth':1000},points_qos={'profile':'sensor_data','reliability':'reliable','depth':10})
            doc['localization_ros'].update(base_frame_id='livox_frame',T_base_imu=TLI,tf_mode='none',publish_map=False,publish_local_map=False,publish_aligned_points=False)
            write(rp,doc)
            # Preserve R2 online algorithm settings and record them (not assumed equivalent to offline replay).
            shutil.copytree(cfg,out/'config')
            exe=Path('/ws/build/install/glim_localization_ros2/lib/glim_localization_ros2/glim_localization_node')
            assert exe.is_file();r['native_ros_node_sha256']=sha(exe);r['config_snapshot']=snapshot(cfg)
            run(['ros2','pkg','executables','glim_localization_ros2'],out,'executables.txt')
            run(['ros2','interface','show','glim_localization_msgs/srv/Initialize'],out,'initialize-interface.txt')
            run(['ros2','interface','show','glim_localization_msgs/msg/LocalizationStatus'],out,'status-interface.txt')
            cmd=[str(exe),'--ros-args','-p','config_path:='+str(cfg/'r2'),'-p','map_path:='+str(mapdir),
                '-p','use_sim_time:=true','-p','autostart:=false','-p','max_queued_frames:=0']
        write(out/'command.json',cmd);log=(out/'native.log').open('w')
        p=subprocess.Popen(cmd,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,cwd=work)
        if method=='S5':
            for attempt in range(12):
                rc,txt=run(['ros2','lifecycle','get','/glim_localization'],out,'lifecycle-before.txt',8)
                if rc==0 and 'unconfigured' in txt:break
                if p.poll() is not None:break
                time.sleep(1)
            for action,state,key in [('configure','inactive','configured'),('activate','active','active')]:
                rc,txt=run(['ros2','lifecycle','set','/glim_localization',action],out,'lifecycle-'+action+'.txt',80)
                rc2,txt2=run(['ros2','lifecycle','get','/glim_localization'],out,'lifecycle-'+state+'.txt',15)
                r[key]=rc==0 and rc2==0 and txt2.strip().split(' ')[0]==state
                if not r[key]:r['blocker']='lifecycle '+action+' did not reach '+state;return
        for i in range(6):
            g=graph(out,p);r['graph']=g
            if g['points_subscriber'] and g['imu_subscriber'] or p.poll() is not None:break
            time.sleep(2)
        topics=r['graph']['topics']
        pose=any(('nav_msgs/msg/Odometry' in t and '/lidar_odometry/pose' in t) for t in topics) if method=='S4' else any(('/glim_localization/pose' in t and 'geometry_msgs/msg/PoseWithCovarianceStamped' in t) for t in topics)
        r['pose_output_topic_discovered']=pose
        r['online_interface_ready']=r['graph']['points_subscriber'] and r['graph']['imu_subscriber'] and r['graph']['process_alive'] and pose and (method=='S4' or (r['configured'] and r['active']))
        if not r['online_interface_ready']:r['blocker']='required live graph signals missing; no replay authorized on this evidence'
        if method=='S5' and os.environ.get('E06_ONLINE_REPLAY_RUNTIME'):
            assert r['online_interface_ready']
            from e06_b2e4b3_online import replay
            r['stage']='E06-B2-E4-B3';r['no_sensor_published']=False
            r['qualification']='native online graph plus independently scored paced replay; no formal accuracy'
            rt=Path(os.environ['E06_ONLINE_REPLAY_RUNTIME'])
            assert read(rt/'manifest.json')['map_sha256']==lock['map_variant']['source_map_sha256']
            if os.environ.get('E06_LONG_PROFILE')=='FULL_CATALOG':r['stage']='E06-B2-E5-E2-R1' if os.environ.get('E06_GLIM_RECOVERY_PROFILE') else 'E06-B2-E5-E1'
            replay(rt,out,p)
    finally:
        stop(p)
        if log:log.close()
        r['map_after']=snapshot(mapdir);r['map_unchanged']=r['map_after']==lock['native_files']
        write(out/'result.json',r);assert r['map_unchanged']
        print(method,'online interface',r['online_interface_ready'],r.get('blocker',''),flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))

