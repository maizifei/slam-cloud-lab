#!/usr/bin/env python3
"""Building00 short/full Super-LIO + OEM7 + HF, no truth until shutdown."""
import collections,json,os,pathlib,signal,subprocess,time
import numpy as np
import yaml
import rclpy,rosbag2_py
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu,NavSatFix
from nav_msgs.msg import Odometry
root=pathlib.Path('i2nav_ready')
out=pathlib.Path(os.environ.get('I2NAV_FUSION_OUTPUT','evidence07c/fusion')).resolve();out.mkdir(parents=True,exist_ok=True)
contract=json.loads((root/'contract.json').read_text())
meta=json.loads((root/'conversion.json').read_text())
base=meta['start_ns']/1e9
imu,lidar,gnss=[contract[k] for k in ('imu_topic','lidar_topic','gps_primary_topic')]
assert gnss=='/novatel/oem7/fix'
mode=os.environ.get('I2NAV_FUSION_MODE','short')
rate=float(os.environ.get('I2NAV_FUSION_RATE','1'))
assert mode in ('short','full') and rate in (1.,2.)
variant=os.environ.get('I2NAV_FUSION_VARIANT','baseline')
assert variant in ('baseline','strict_cov','innovation','recovery')
duration=120. if mode=='short' else (meta['end_ns']-meta['start_ns'])/1e9
if mode=='full':
    assert meta['counts']=={imu:248858,lidar:12442,gnss:1244,contract['gps_secondary_topic']:1244}
    assert duration>1240
expected_imu=24000 if mode=='short' else meta['counts'][imu]
expected_gnss=120 if mode=='short' else meta['counts'][gnss]
def save(name,obj):
    (out/name).write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
    print(name,json.dumps(obj,allow_nan=False),flush=True)
def stop(p):
    if p.poll() is None:
        p.send_signal(signal.SIGINT)
        try:p.wait(30)
        except subprocess.TimeoutExpired:p.kill();p.wait()
    return p.returncode
# Verify same static start as Access-07A/B, using sensor data only.
reader=rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=str(root/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
reader.set_filter(rosbag2_py.StorageFilter(topics=[imu]))
samples=[]
while reader.has_next():
    _,raw,t=reader.read_next()
    if t/1e9-base>=2:break
    m=deserialize_message(raw,Imu)
    a=m.linear_acceleration;g=m.angular_velocity
    samples.append([a.x,a.y,a.z,g.x,g.y,g.z])
del reader
a=np.array(samples)
gyro=float(np.sqrt(np.mean(np.sum(a[:,3:]**2,axis=1))))
acc=float(np.linalg.norm(np.std(a[:,:3],axis=0)))
grav=float(np.linalg.norm(np.mean(a[:,:3],axis=0)))
save('static.json',{'count':len(a),'gyro_rms':gyro,'acc_vector_std':acc,'mean_acc_norm':grav})
assert len(a)>=350 and gyro<=.05 and acc<=.25 and 9<=grav<=10.6
# Exact upstream MID360 configuration and D1 extrinsics (same as Access-07 baseline).
p=yaml.safe_load(pathlib.Path('ws/src/super-lio/src/super_lio/config/livox_360.yaml').read_text())
v=p['/**']['ros__parameters']
v['lio.ros.imu_topic']=imu;v['lio.ros.lidar_topic']=lidar
T=np.asarray(contract['T_I_L'])
v['lio.extrinsic.lidar_imu']=np.r_[T[:3,3],T[:3,:3].T.reshape(-1)].tolist()
for k in ('lio.output.map','lio.output.dense','lio.output.plan_env_world','lio.output.plan_env_body','lio.output.ml_map','lio.output.planner','lio.map.save_map','lio.output.robot'):v[k]=False
v['lio.eva.timer']=True
(out/'super_lio.yaml').write_text(yaml.safe_dump(p,sort_keys=False))
cfg=yaml.safe_load(pathlib.Path('config/rtk_slam/experiment.yaml').read_text())
cfg['sequence']='building00'
cfg['frames']['t_imu_antenna_m']=contract['gnss_lever_I_m']
cfg['frames']['t_imu_base_m']=[0.,0.,0.] # export at same internal IMU point as transformed truth
cfg['initialize'].update(minimum_fixed_samples=10,minimum_horizontal_span_m=5.,max_horizontal_fit_rmse_m=.6,max_subwindow_yaw_difference_deg=12.,max_pair_time_difference_s=.035)
cfg['gnss'].update(rate_hz=1.,topic=gnss,quality_source='NavSatFix valid status and PSD covariance (not RTK-fixed)',accepted_quality_codes=[],min_sigma_enu_m=[.10,.10,.30],fallback_sigma_enu_m=[1.,1.,2.],recovery_consecutive_fixes=2)
(out/'experiment.yaml').write_text(yaml.safe_dump(cfg))
subprocess.run(['python3','scripts/render_params.py',str(out/'experiment.yaml'),str(out/'adapter_params.yaml'),str(out),'baseline'],check=True)
if variant!='baseline':
    param_path=out/'adapter_params.yaml'
    params=yaml.safe_load(param_path.read_text())
    aparams=params['/rtk_hf_estimator']['ros__parameters']['adapter']
    if variant=='strict_cov':aparams['i2nav_strict_cov']=True
    else:aparams['gnss_quality_mode']=variant
    param_path.write_text(yaml.safe_dump(params))
save('contract_used.json',{'imu':imu,'lidar':lidar,'gnss':gnss,'rate_hz':1,'lever_I_m':contract['gnss_lever_I_m'],'output_reference':'internal IMU; base offset zero','motion_heading':'causal HF local state + OEM7 antenna positions; no heading factor; no truth','fixed_status_claim':False,'gnss_sigma_floor_m':[.1,.1,.3],'graph': 'unchanged RTK-SLAM HF core baseline; QR; no alignment hold','gnss_variant':variant,'truth_read_after_shutdown':True})
lio_bin=subprocess.check_output(['ros2','pkg','prefix','super_lio'],text=True).strip()+'/lib/super_lio/super_lio_node'
hf_bin=str(pathlib.Path('i2nav_hf_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator').resolve())
assert os.access(lio_bin,os.X_OK) and os.access(hf_bin,os.X_OK)
rclpy.init();node=Node('i2nav_hf_monitor')
counts=collections.Counter()
def bump(k):
    def cb(msg):counts[k]+=1
    return cb
subs=[node.create_subscription(Imu,imu,bump('imu'),qos_profile_sensor_data),
      node.create_subscription(NavSatFix,gnss,bump('gnss'),qos_profile_sensor_data),
      node.create_subscription(Odometry,'/lio/odom',bump('lio'),qos_profile_sensor_data),
      node.create_subscription(Odometry,'/rtk/fused_enu',bump('global'),qos_profile_sensor_data)]
processes=[];player=None;survived=False;timed_out=False;ready=False; replay_wall=None
with (out/'lio.log').open('w') as llog,(out/'hf.log').open('w') as hlog,(out/'player.log').open('w') as plog:
    try:
        env=dict(os.environ,HF_GRAVITY_MODE='baseline',HF_LIO_STATE_FILE=str(out/'lio_filter_state.csv'))
        lio=subprocess.Popen([lio_bin,'--ros-args','--params-file',str(out/'super_lio.yaml'),'-p','use_sim_time:=true'],stdout=llog,stderr=subprocess.STDOUT,env=env);processes.append(lio)
        hf=subprocess.Popen([hf_bin,'--ros-args','--params-file','config/rtk_slam/hf_core.yaml','--params-file',str(out/'adapter_params.yaml'),'-p','use_sim_time:=true','-r','/imu_topic:='+imu,'-r','/rtk/fixed:='+gnss],stdout=hlog,stderr=subprocess.STDOUT);processes.append(hf)
        deadline=time.monotonic()+20
        while time.monotonic()<deadline and all(p.poll() is None for p in processes):
            rclpy.spin_once(node,timeout_sec=.1)
            if node.count_publishers('/lio/odom')>=1 and node.count_subscribers(lidar)>=1 and node.count_subscribers(imu)>=3 and node.count_subscribers(gnss)>=2:
                ready=True;break
        save('discovery.json',{'ready':ready,'imu_subscribers':node.count_subscribers(imu),'lidar_subscribers':node.count_subscribers(lidar),'gnss_subscribers':node.count_subscribers(gnss),'lio_publishers':node.count_publishers('/lio/odom')})
        if ready:
            replay_start=time.monotonic()
            player=subprocess.Popen(['ros2','bag','play',str(root/'bag'),'--start-offset','0','--playback-duration',str(duration),'--rate',str(rate),'--clock','--delay','3','--disable-keyboard-controls','--topics',lidar,imu,gnss],stdout=plog,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+duration/rate+120
            while player.poll() is None and time.monotonic()<deadline and all(p.poll() is None for p in processes):rclpy.spin_once(node,timeout_sec=.025)
            timed_out=player.poll() is None and time.monotonic()>=deadline
            if player.poll() is None:stop(player)
            replay_wall=time.monotonic()-replay_start
            end=time.monotonic()+10
            while time.monotonic()<end and all(p.poll() is None for p in processes):rclpy.spin_once(node,timeout_sec=.05)
            survived=all(p.poll() is None for p in processes)
    finally:
        if player is not None and player.poll() is None:stop(player)
        exit_codes=[stop(p) for p in processes]
        node.destroy_node();rclpy.shutdown()
save('runtime.json',{'ready':ready,'survived':survived,'timed_out':timed_out,'player_exit':None if player is None else player.returncode,'node_exit_codes':exit_codes,'monitor_received':dict(counts),'mode':mode,'rate':rate,'variant':variant,'requested_duration_s':duration,'replay_wall_s':replay_wall,'expected_imu':expected_imu,'expected_gnss':expected_gnss})
summary_path=out/'adapter_summary.json'
summary=json.loads(summary_path.read_text()) if summary_path.is_file() else {}
save('fusion_summary.json',summary)
quality_file=out/'gnss_quality.csv'
if quality_file.is_file():
    import csv
    qrows=list(csv.DictReader(quality_file.open()))
    save('gate_decisions.json',{'variant':variant,'rows':len(qrows),'reason_counts':dict(collections.Counter(row['reason'] for row in qrows)),'accepted_counts':dict(collections.Counter(row['accepted'] for row in qrows))})
def read_traj(name):
    path=out/name
    if not path.is_file() or path.stat().st_size==0:return np.empty((0,8))
    a=np.loadtxt(path,ndmin=2)
    assert a.shape[1]==8 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0),name
    assert np.max(abs(np.linalg.norm(a[:,4:],axis=1)-1))<.002,name
    return a
l,h,g=[read_traj(n) for n in ('lio_local.tum','hf_local.tum','traj_online.txt')]
def span(a):return float(a[-1,0]-a[0,0]) if len(a)>1 else 0.
def describe(a):
    d=np.diff(a[:,0])
    return {'rows':len(a),'span_s':span(a),'start_s':float(a[0,0]-base) if len(a) else None,'end_s':float(a[-1,0]-base) if len(a) else None,'max_gap_s':float(d.max()) if len(d) else None,'p95_gap_s':float(np.percentile(d,95)) if len(d) else None,'distance_m':float(np.linalg.norm(np.diff(a[:,1:4],axis=0),axis=1).sum()) if len(a)>1 else 0.}
save('trajectory_stats.json',{'lio':describe(l),'hf_local':describe(h),'hf_global':describe(g)})
# Only now read evaluation truth. No truth-based estimator origin or initialization.
truth=np.loadtxt(root/'truth_mid360_enu_flu.tum')
accuracy={'status':'insufficient overlap'}
common=0
quality=[]
if mode=='full':
    # Offline diagnostic only. Read reported covariance/validity directly from the source bag.
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(root/'bag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[gnss]))
    while reader.has_next():
        _,raw,_=reader.read_next()
        m=deserialize_message(raw,NavSatFix)
        ts=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        C=np.asarray(m.position_covariance,dtype=float).reshape(3,3)
        C=(C+C.T)/2
        sig=np.sqrt(np.maximum(np.diag(C),0.))
        valid=bool(m.status.status>=0 and np.isfinite([m.latitude,m.longitude,m.altitude]).all() and abs(m.latitude)<=90 and abs(m.longitude)<=180 and m.position_covariance_type!=0 and np.isfinite(C).all() and np.linalg.eigvalsh(C).min()>0 and np.all(np.diag(C)<=[25,25,100]))
        cls=0 if not valid else (2 if max(sig[:2])>.5 or sig[2]>1. else 1)
        quality.append([ts,m.status.status,m.position_covariance_type,*sig,cls,m.latitude,m.longitude,m.altitude])
    del reader
    quality=np.array(quality,dtype=float)
    assert len(quality)==expected_gnss and np.all(np.diff(quality[:,0])>0)
    np.savetxt(out/'gnss_timeline.csv',quality,delimiter=',',header='timestamp,status,covariance_type,sigma_e_m,sigma_n_m,sigma_u_m,quality_class,lat_deg,lon_deg,alt_m',comments='',fmt='%.9f')
    segments=[]
    beg=0
    for i in range(1,len(quality)+1):
        if i==len(quality) or quality[i,6]!=quality[beg,6]:
            if quality[beg,6]!=1:
                segments.append({'start_s':float(quality[beg,0]-base),'end_last_epoch_s':float(quality[i-1,0]-base),'epochs':i-beg,'class':int(quality[beg,6])})
            beg=i
    save('gnss_quality_segments.json',{'classes':{'0':'rejected by unchanged admission rule','1':'eligible nominal covariance','2':'eligible elevated covariance (H>0.5 m or U>1 m)'},'counts':{str(k):int(np.sum(quality[:,6]==k)) for k in (0,1,2)},'segments':segments,'note':'Reported covariance classification, not independently verified RTK or outage ground truth.'})
if min(len(l),len(g),len(truth))>20:
    t=l[(l[:,0]>=max(g[0,0],truth[0,0]))&(l[:,0]<=min(g[-1,0],truth[-1,0])),0]
    common=len(t)
    if common>=200 and t[-1]-t[0]>=20:
        def interp(a):return np.column_stack([np.interp(t,a[:,0],a[:,i]) for i in range(1,4)])
        y=interp(truth);lp=interp(l);gp=interp(g)
        early=t<=t[0]+20
        def metric(e):
            return {'rmse_m':float(np.sqrt(np.mean(np.sum(e*e,axis=1)))),'horizontal_rmse_m':float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))),'vertical_rmse_m':float(np.sqrt(np.mean(e[:,2]**2))),'end_m':float(np.linalg.norm(e[-1]))}
        def align(x,fit,yaw):
            xm=x[fit].mean(axis=0);ym=y[fit].mean(axis=0);R=np.eye(3)
            if yaw:
                U,_,V=np.linalg.svd((x[fit,:2]-xm[:2]).T@(y[fit,:2]-ym[:2]))
                D=np.eye(2);D[-1,-1]=np.linalg.det(U@V);R[:2,:2]=U@D@V
            q=x@R+(ym-xm@R);err=q-y
            result={'all':metric(err),'fit_count':int(fit.sum()),'yaw_deg':float(np.rad2deg(np.arctan2(R[0,1],R[0,0]))),'translation_m':(ym-xm@R).tolist()}
            if (~fit).sum()>5:result['post_fit']=metric(err[~fit])
            return result,q
        la,al=align(lp,early,True);ga,ag=align(gp,early,False)
        gy,agy=align(gp,early,True)
        allfit=np.ones(common,dtype=bool)
        a_l,_=align(lp,allfit,True);a_g,_=align(gp,allfit,True)
        accuracy={'status':'diagnostic','common_samples':common,'common_duration_s':float(t[-1]-t[0]),'pure_lio_initial_20s_yaw':la,'hf_initial_20s_translation_only':ga,'hf_initial_20s_yaw':gy,'pure_lio_global_yaw':a_l,'hf_global_yaw':a_g,'datum_note':'Truth local ENU and GNSS ENU origins differ; these are evaluation-only alignments, not absolute geodetic errors. Identical common times; HF translation-only preserves its causal yaw.'}
        np.savetxt(out/'comparison.csv',np.column_stack([t,y,al,ag,agy]),delimiter=',',header='timestamp,truth_e,truth_n,truth_u,lio_e,lio_n,lio_u,hf_e,hf_n,hf_u,hf_yaw_e,hf_yaw_n,hf_yaw_u',comments='',fmt='%.9f')
        if mode=='full':
            ix=np.searchsorted(quality[:,0],t,side='right')-1
            safe=np.maximum(ix,0);age=t-quality[safe,0]
            qclass=np.where((ix>=0)&(age<=1.6),quality[safe,6],-1)
            by_quality={}
            for k in (-1,0,1,2):
                mask=qclass==k
                if mask.sum():
                    by_quality[str(k)]={'samples':int(mask.sum()),'lio':metric((al-y)[mask]),'hf_causal_yaw':metric((ag-y)[mask]),'hf_yaw_fit':metric((agy-y)[mask])}
            save('quality_accuracy.json',{'by_class':by_quality,'note':'Common times, fixed initial alignment; class -1 is no recent source GNSS epoch. Not a controlled deprivation test.'})
save('accuracy.json',accuracy)
gates={'runtime_ok':bool(ready and survived and not timed_out and player is not None and player.returncode==0 and all(x==0 for x in exit_codes)),'lio_count':len(l)>=1000,'lio_span':span(l)>=105,'lio_submitted':summary.get('lio_submitted',0)>=900,'hf_local_span':span(h)>=90,'sensor_monitor_imu':counts['imu']>=.98*24000,'sensor_monitor_gnss':counts['gnss']>=110,'primary_received':summary.get('gnss_seen',0)>=110,'motion_heading_lock':bool(summary.get('heading_locked',False)),'gnss_submissions':summary.get('gnss_submitted',0)>=20,'global_span':span(g)>=25,'common_truth_overlap':bool(common>=200 and accuracy['status']=='diagnostic')}
if mode=='full':
    gates.update(lio_count=len(l)>=int(.95*meta['counts'][lidar]),lio_span=span(l)>=duration-15,lio_submitted=summary.get('lio_submitted',0)>=int(.90*meta['counts'][lidar]),hf_local_span=span(h)>=duration-20,sensor_monitor_imu=counts['imu']>=.98*expected_imu,sensor_monitor_gnss=counts['gnss']>=.98*expected_gnss,primary_received=summary.get('gnss_seen',0)>=.98*expected_gnss,gnss_submissions=summary.get('gnss_submitted',0)>=(.80*expected_gnss if variant=='baseline' else 20),global_span=span(g)>=duration-120,common_truth_overlap=bool(common>=10800 and accuracy['status']=='diagnostic'),heading_lock_within_120s=bool(len(g) and g[0,0]-base<120),lio_max_gap_under_1s=bool(len(l)>1 and np.diff(l[:,0]).max()<1),hf_global_max_gap_under_1s=bool(len(g)>1 and np.diff(g[:,0]).max()<1))
save('gates.json',{k:bool(v) for k,v in gates.items()})
assert all(gates.values()),gates
