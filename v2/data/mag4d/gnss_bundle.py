"""Mag4D candidate through the existing V2 bundle and local CAS interfaces."""
import csv,os,sys,json,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
DATA=HERE.parent
sys.path[:0]=[str(DATA),str(DATA.parent/'runner')]
import bundle,native
from common import canonical,digest,write,require
from gnss_normalizer import convert
from contract_loader import load,fingerprint
def build(db,pose,root,receipts,sequence):
    counts,ref_count={'campus_day_fwd_01':((12039,240805,1204),12038),'circle_day_fwd_rev_06':((7631,152603,1288),7631)}[sequence]
    deps=[HERE/'gnss_bundle.py',HERE/'gnss_normalizer.py',HERE/'contract_loader.py',HERE/'expansion-lock.json',HERE/'reference-map-lock.json',DATA/'bundle.py',DATA/'common.py',DATA/'plugins/gdrive.py',DATA.parent/'runner/native.py']
    profile='mag4d-gnss-candidate-v1'
    spec=dict(dataset='mag4d',sequence=sequence,provider='gdrive-rclone',normalizer=profile,snapshot=profile,topics={'lidar':'/livox/lidar','imu':'/livox/imu','gnss':'/ublox_gps_node/fix'},sequence_lock={'counts':dict(zip(('/livox/lidar','/livox/imu','/ublox_gps_node/fix'),counts))},reference_scope='dataset_provided_unverified_independence',dependencies={str(p.relative_to(DATA.parent)):digest(p) for p in deps},source_locks=receipts)
    spec['parameter_fingerprint']=fingerprint(HERE)
    _,docs=load(HERE)
    spec['contract_key']=canonical(spec)
    def normalizer(s,dst):
        a=convert(db,dst/'sensors')
        (dst/'reference').mkdir()
        with pose.open() as src,(dst/'reference'/'trajectory.tum').open('w') as out:
            n=0
            for row in csv.DictReader(src):
                out.write(' '.join(row[k] for k in ('timestamp','x','y','z','qx','qy','qz','qw'))+'\n')
                n+=1
        require(n==ref_count,'reference count')
        cal=dict(verified=False,lidar_imu_transform=docs['calibration-source.json']['T_imu_lidar'],imu_acceleration_unit='m/s^2',imu_scale_candidate=docs['sensor-contract.json']['imu']['scale'],pose_frame_verified=False,gnss_lever_arm_m=None,gnss_lever_arm_verified=False)
        obs=dict(lidar='sensor_msgs/msg/PointCloud2',point_time='absolute_epoch_ns_float64',lidar_header='scan_start',reference_stamp='scan_end',imu_acceleration_unit='m/s^2',gnss_available=True,gnss='sensor_msgs/msg/NavSatFix',gnss_rtk=False)
        return a,cal,obs,a['counts']
    old=Path.cwd()
    root=root.resolve()
    root.mkdir()
    try:
        os.chdir(root)
        write(Path('source-receipt.json'),dict(provider=spec['provider'],files=receipts))
        bundle.NORMALIZERS[profile]=normalizer
        m=bundle.normalize(spec,Path('bundle'))
        require(bundle.verify(spec,Path('bundle'))==m,'common verifier mismatch')
        native.publish(spec,Path('bundle'),Path('store'))
        view=native.restore(spec,Path('store'),Path('view'))
        require(native.check_input(Path('view'))==view,'consumer verification mismatch')
        require(not any(k.startswith('reference/') for k in view['files']),'reference leaked')
        # Real unprivileged process checks, including direct access to private inputs.
        root.parent.chmod(0o711)
        root.chmod(0o711)
        user='mag4d-check'
        def check(*args):
            subprocess.run(['runuser','-u',user,'--',*map(str,args)],check=True)
        check('test','!','-x',root/'store')
        check('test','!','-r',root/'store'/spec['contract_key']/'reference/trajectory.tum')
        check('test','!','-r',db)
        check('test','!','-r',pose)
        check('test','!','-w',root/'view')
        check('test','!','-w',root/'view/sensors')
        for name in [*view['files'],'input-manifest.json']:
            check('test','-r',root/'view'/name)
            check('test','!','-w',root/'view'/name)
        check(sys.executable,'-c',"import sqlite3,sys; c=sqlite3.connect('file:'+sys.argv[1]+'?mode=ro&immutable=1',uri=True); assert c.execute('select count(*) from messages').fetchone()[0]==int(sys.argv[2])",root/'view/sensors/sensors.db3',sum(counts))
        return dict(common_verifier_pass=True,cold_publish=True,warm_restore=True,consumer_view_pass=True,reference_excluded=True,runner_isolation_verified=True,calibration_verified=False,promotion=False,contract_key=spec['contract_key'],topic_inventory=m['topic_inventory'],consumer_files=view['files'])
    finally:
        bundle.NORMALIZERS.pop(profile,None)
        os.chdir(old)
