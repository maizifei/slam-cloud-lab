"""Concurrent real search/ICP + real DDS HF, paced immutable IMU/LIO/deskewed tapes.
Do not replay prior candidate results/timing. Never expose post-startup PCD before source-state delivery.
"""
import argparse,collections,csv,json,math,os,grp,pathlib,queue,subprocess,threading,time,resource
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from ros_map_bridge import QOS,odom,set_time,ns,jsonmsg
from c0b3delay_ros_driver import HistoryBridge
from map_bridge_gate import require
from c0a_prepare import read,write,digest,REQ as GATE
from map_observation_contract import record
from startup_guard import approve
HERE=pathlib.Path(__file__).resolve().parent
def yaw(R):return math.degrees(math.atan2(R[1,0],R[0,0]))
def map_gauge(seed,first):
    rot=Rotation.from_euler('z',seed[5]-yaw(Rotation.from_quat(first[3:]).as_matrix()),degrees=True)
    pos=np.array(seed[:3])-rot.apply(first[:3]);return pos,rot
def map_pose(pos,rot,local):
    return np.r_[pos+rot.apply(local[:3]),(rot*Rotation.from_quat(local[3:])).as_quat()].tolist()
def run(inp,root,out,exe,matcher,arm):
    on=arm=='clean';config=read(GATE);req=read(HERE/'a2c0b3c2-request.json');s=read(inp/'live-receipt.json');boot=int(s['bootstrap_ns']);ref=int(s['bootstrap_source_ns']);origin=int(s['origin_ns'])
    local={int(l.split()[0]):list(map(float,l.split()[1:])) for l in (inp/'local.txt').read_text().splitlines()}
    imus=[(int(l.split()[0]),list(map(float,l.split()[1:]))) for l in (inp/'imu.txt').read_text().splitlines()]
    require(imus[0][0]==origin and len(local)==s['local_count'] and len(imus)==s['imu_count'],'sensor tape identity')
    master=root/'input/packets';rows=[l.split() for l in (master/'packets.txt').read_text().splitlines()]
    packets={int(row[1]):row for row in rows};require(len(packets)==s['dense_count'] and list(packets)[4]==ref,'startup packet identity')
    require(all(local[int(row[1])]==list(map(float,row[2:])) for row in rows),'atomic cloud/local pose identity')
    if on:
        manifest=read(out.parent/'map_manifest.json');clouds=read(out.parent/'dense-packet-source.json')['cloud_sha256']
        require(manifest['map_sha256']==config['map_sha256'],'map lock')
        stage=root/'live-released';stage.mkdir(mode=0o550);os.chown(stage,0,grp.getgrnam('map-bench').gr_gid);stage.chmod(0o550)
        # Master and reference data must be inaccessible to workers. Only released links in stage.
        master.chmod(0o500)
        for role in ('map-seed','map-bench'):
            for d in (master,root/'private',inp):
                subprocess.run(['runuser','-u',role,'--','test','!','-x',str(d)],check=True)
    out.mkdir(parents=True,exist_ok=True)
    lock=dict(config,bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),expected_imu_count=s['imu_count'],expected_native_lio_count=s['expected_native_lio_count'],max_lio_delivery_ns=s['max_lio_delivery_ns'],max_imu_tick_ns=s['max_imu_tick_ns'])
    config_path=out/'consumer-config.json';write(config_path,lock)
    prefix='/v2/map_c0b3live/'+arm;bridge=HistoryBridge(prefix,config);driver=Node('driver_'+arm);ex=SingleThreadedExecutor();ex.add_node(bridge);ex.add_node(driver)
    clock=driver.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    lp=driver.create_publisher(Odometry,prefix+'/lio_state',QOS);ip=driver.create_publisher(Imu,prefix+'/imu',QOS);rp=driver.create_publisher(String,prefix+'/record',QOS);ap=driver.create_publisher(String,prefix+'/approval',QOS);bp=driver.create_publisher(String,prefix+'/local_bootstrap',QOS);sp=driver.create_publisher(String,prefix+'/seed',QOS);fp=driver.create_publisher(String,prefix+'/finish',QOS)
    acks=collections.Counter();ack_clock={};output={'propagated':{},'optimized':{},'map_world':{}}
    reg=None
    def on_ack(m):
        acks[m.data]+=1;ack_clock[m.data]=time.monotonic_ns()
        require(not m.data.startswith('reject,'),'unexpected consumer rejection: '+m.data)
    def on_pose(m,kind):
        require(m.header.frame_id==('prior_map' if kind=='map_world' else 'hf_world'),'output frame');n=ns(m.header.stamp)
        require(kind!='map_world' or (reg is not None and n>=reg),'premature global DDS output')
        v=m.pose;vals=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w]
        require(all(map(math.isfinite,vals)) and n not in output[kind],'DDS output data');output[kind][n]=vals
    subs=[driver.create_subscription(String,prefix+'/ack',on_ack,QOS),driver.create_subscription(PoseStamped,prefix+'/fused_pose',lambda m:on_pose(m,'propagated'),QOS),driver.create_subscription(PoseStamped,prefix+'/optimized_pose',lambda m:on_pose(m,'optimized'),QOS),driver.create_subscription(PoseStamped,prefix+'/map_pose',lambda m:on_pose(m,'map_world'),QOS)]
    log=(out/'native.log').open('w');proc=subprocess.Popen([str(exe.resolve()),arm,prefix,str(out.resolve()),str(config_path.resolve())],stdout=log,stderr=subprocess.STDOUT)
    def wait(pred,why,timeout=5):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:
            require(proc.poll() is None or proc.returncode==0,'consumer exited; inspect native.log')
            ex.spin_once(timeout_sec=.002)
        require(pred(),why)
    def got(k):return acks[k]==1
    def advance(n):
        m=Clock();set_time(m.clock,n);end=time.monotonic()+4
        while bridge.get_clock().now().nanoseconds!=n and time.monotonic()<end:
            clock.publish(m);ex.spin_once(timeout_sec=.002)
        require(bridge.get_clock().now().nanoseconds==n,'clock timeout')
    events=(out/'live-events.jsonl').open('w');trace=(out/'matcher-stream.csv').open('w');err=(out/'matcher.stderr.log').open('w')
    def journal(x):
        events.write(json.dumps(x,allow_nan=False)+'\n');events.flush()
    qstart=queue.Queue();qmatch=queue.Queue();stproc=None;worker=None;start_thread=None;read_thread=None;header=None;eof=False;receipt=None;pending=None;Mpos=Mrot=None;start_ns=None
    def sensor_wall(w):return origin+w-start_ns
    def seed_search():
        nonlocal stproc
        try:
            begin=time.monotonic_ns();pub=root/'input';result=root/'startup-results';cmd=['runuser','-u','map-seed','--','env','-i','HOME=/home/map-seed','PATH=/usr/bin:/bin','OPENBLAS_NUM_THREADS=1','/usr/bin/python3',str(root/'code/v2/map/yaw_search_fast.py'),'--map',str(pub/'map.pcd'),'--packets',str(pub/'startup'),'--seed',str(pub/'prior.txt'),'--out',str(result)]
            with (out/'startup-worker.log').open('w') as f:
                stproc=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,cwd=root)
                require(stproc.wait(timeout=120)==0,'startup search failed')
            search_done=time.monotonic_ns();appr=approve(result,pub/'map.pcd',pub/'startup',pub/'prior.txt',read(HERE/'a2b2b-request.json'))
            for f in ('yaw-search.json','yaw-seed.txt','startup-approval.json'):
                (out/f).write_bytes((result/f).read_bytes())
            require(appr['approved'] and appr['approved_seed_sha256']==config['startup_seed_sha256'],'fresh seed gate/identity')
            seedpath=result/'approved-seed.txt';seed=list(map(float,seedpath.read_text().split()));require(digest(seedpath.read_bytes())==appr['approved_seed_sha256'],'approved seed file')
            (out/'approved-seed.txt').write_bytes(seedpath.read_bytes());finished=time.monotonic_ns()
            qstart.put((dict(receipt=appr,seed=seed,begin_wall_ns=str(begin),search_done_wall_ns=str(search_done),approved_wall_ns=str(finished)),None))
        except Exception as e:qstart.put((None,repr(e)))
    def reader():
        try:
            for line in worker.stdout:
                at=time.monotonic_ns();trace.write(line);trace.flush();qmatch.put((at,line.rstrip('\n')))
        finally:qmatch.put((time.monotonic_ns(),None))
    def start_match(t,pose):
        # Use the freshly approved map/odom gauge and only the first eligible *already released* local state.
        v=map_pose(Mpos,Mrot,pose);seed=[*v[:3],0.,0.,yaw(Rotation.from_quat(v[3:]).as_matrix())]
        f=root/'live-tracking-seed.txt';f.write_text(' '.join(map(str,seed))+'\n');os.chown(f,0,grp.getgrnam('map-bench').gr_gid);f.chmod(0o440)
        journal(dict(type='matcher_start',source_ns=str(t),wall_ns=str(time.monotonic_ns()),seed=seed,seed_sha256=digest(f.read_bytes())))
        require(worker is not None and header is not None and not eof,'prewarmed map worker unavailable')
        worker.stdin.write(' '.join(map(str,seed))+'\n');worker.stdin.flush()
    def prewarm_matcher():
        nonlocal worker,read_thread
        require(not list(stage.iterdir()),'prewarm stage must be empty')
        # Map/index only: no seed path, no packet lines, no released files until new source.
        journal(dict(type='matcher_prewarm',wall_ns=str(time.monotonic_ns()),map_only=True))
        cmd=['runuser','-u','map-bench','--','env','-i','HOME=/home/map-bench','PATH=/usr/bin:/bin',str(matcher),str(root/'input/map.pcd'),str(stage),'-','gravity_stream','-']
        worker=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1,cwd=root)
        read_thread=threading.Thread(target=reader,daemon=True);read_thread.start()
        deadline=time.monotonic()+30
        while header is None and time.monotonic()<deadline:
            require(worker.poll() is None,'matcher prewarm failed')
            drain();time.sleep(.001)
        require(header is not None and not eof and not list(stage.iterdir()),'map prewarm readiness')
    def drain():
        nonlocal header,pending,eof
        while True:
            try:at,line=qmatch.get_nowait()
            except queue.Empty:break
            if line is None:eof=True;continue
            if header is None:
                require(line.startswith('stamp_ns,accepted,'),'matcher header');header=next(csv.reader([line]));journal(dict(type='matcher_ready',wall_ns=str(at)));continue
            row=dict(zip(header,next(csv.reader([line]))));require(len(row)==len(header),'matcher row size')
            require(pending is not None and int(row['stamp_ns'])==pending['source'] and 'result' not in pending,'matcher result order')
            pending.update(result=row,receipt_wall=at)
            journal(dict(type='matcher_result',source_ns=str(pending['source']),receipt_wall_ns=str(at),record=record(row,pending['source'],pending['sha'],manifest,dict(map_frame='prior_map',child_frame='imu',schema_version='map-observation-v0.1-offline',clock_domain='dataset_local_lio_state_stamp'))))
    delivered=[];decisions=collections.Counter();lrows=list(local.items());li=0;booted=False;max_late=0.;lateness=[];startup_release_wall=None;matcher_seeded=False
    try:
        wait(lambda:ip.get_subscription_count()==1 and lp.get_subscription_count()==2 and all(p.get_subscription_count()>=1 for p in (clock,rp,ap,bp,sp,fp,bridge.pose_pub,bridge.status_pub)) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
        if on:prewarm_matcher()
        start_ns=time.monotonic_ns();journal(dict(type='clock_origin',wall_ns=str(start_ns),source_ns=str(origin)))
        for n,v in imus:
            target=start_ns+n-origin;remaining=target-time.monotonic_ns()
            if remaining>0:time.sleep(remaining*1e-9)
            late=(time.monotonic_ns()-target)*1e-9;lateness.append(late);max_late=max(max_late,late)
            m=Imu();set_time(m.header.stamp,n);m.header.frame_id='livox_imu';m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=v[:3];m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=v[3:]
            ip.publish(m);wait(lambda:got(f'imu,{n}'),'IMU ack')
            drain()
            # Apply a completed candidate at the first delivered IMU tick at/after its observed wall receipt.
            if pending is not None and 'result' in pending and n>=sensor_wall(pending['receipt_wall']):
                t=pending['source'];row=pending['result'];rec=record(row,t,pending['sha'],manifest,dict(map_frame='prior_map',child_frame='imu',schema_version='map-observation-v0.1-offline',clock_domain='dataset_local_lio_state_stamp'))
                wall=time.monotonic_ns()
                if n-t>req['max_age_ns'] or sensor_wall(wall)-t>req['max_age_ns']:
                    why='stale_wall_or_sensor'
                else:
                    require(reg is not None and t>reg and t in bridge.history,'source history available')
                    advance(n);wall=time.monotonic_ns()
                    if sensor_wall(wall)-t>req['max_age_ns']:why='stale_wall_or_sensor'
                    else:
                        why='diagnostic_pose' if rec['observation_valid'] else 'matcher_rejected'
                        rp.publish(jsonmsg(rec));wait(lambda:got(f'status,{t},{why}'),'live map status')
                        if why=='diagnostic_pose':
                            wait(lambda:got(f'map,{t}'),'live map factor')
                            delivered.append(dict(source_ns=str(t),release_wall_ns=str(pending['release_wall']),receipt_wall_ns=str(pending['receipt_wall']),publish_wall_ns=str(wall),ack_wall_ns=str(ack_clock[f'map,{t}']),delivery_ns=str(n),latest_lio_ns=str(bridge.state_stamp)))
                decisions[why]+=1;journal(dict(type='map_decision',source_ns=str(t),receipt_wall_ns=str(pending['receipt_wall']),publish_or_reject_wall_ns=str(wall),delivery_ns=str(n),reason=why,valid=rec['observation_valid']));pending=None
            # Search result is only visible to graph after real search + guard finish and sensor clock catches up.
            if receipt is None:
                try:receipt,error=qstart.get_nowait()
                except queue.Empty:pass
                else:require(error is None,error);journal(dict(type='startup_receipt',**receipt))
            if reg is None and receipt is not None and n>=sensor_wall(int(receipt['approved_wall_ns'])):
                require(booted,'local must initialize first');reg=n;available=sensor_wall(int(receipt['approved_wall_ns']))
                require(0<=n-available<=s['max_imu_tick_ns'],'approval tick')
                Mpos,Mrot=map_gauge(receipt['seed'],local[list(packets)[0]]);mo=np.r_[Mpos,Mrot.as_quat()].tolist();mi=map_pose(Mpos,Mrot,local[ref])
                advance(n);ap.publish(jsonmsg(dict(receipt=receipt['receipt'],input_end_ns=ref)));wait(lambda:bridge.gate.approved_at==n,'fresh bridge approval')
                sp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(available),map_id=config['map_id'],map_sha256=config['map_sha256'],seed_sha256=receipt['receipt']['approved_seed_sha256'],diagnostic_only=True,map_odom=mo,map_imu=mi)))
                wait(lambda:got(f'registered,{n}'),'native late registration');journal(dict(type='registration',source_ns=str(n),actual_available_source_ns=str(available),wall_ns=str(time.monotonic_ns()),map_odom=mo,map_imu=mi))
            while li<len(lrows) and lrows[li][0]+req['local_delivery_ns']<=n:
                t,p=lrows[li];li+=1;lp.publish(odom(t,'lio_world','imu',p[:3],p[3:]));wait(lambda:got(f'lio,{t}') and bridge.state_stamp==t,'LIO ack')
                if not on or t not in packets:continue
                row=packets[t];wall=time.monotonic_ns()
                if t==ref:
                    require(start_thread is None,'duplicate startup');startup_release_wall=wall;journal(dict(type='startup_launch',source_ns=str(t),wall_ns=str(wall)))
                    start_thread=threading.Thread(target=seed_search,daemon=True);start_thread.start()
                if reg is None or t<=reg:
                    decisions['startup_withheld']+=1;journal(dict(type='scan_withheld',source_ns=str(t),wall_ns=str(wall),reason='startup_withheld'));continue
                if pending is not None:
                    decisions['busy_drop']+=1;journal(dict(type='scan_withheld',source_ns=str(t),wall_ns=str(wall),reason='busy_drop'));continue
                name=row[0];require(pathlib.Path(name).name==name,'cloud path');h=digest((master/name).read_bytes());require(h==clouds[name],'source PCD hash')
                os.link(master/name,stage/name)
                if not matcher_seeded:
                    start_match(t,p);matcher_seeded=True
                require(worker.poll() is None and not eof,'matcher exited')
                release=time.monotonic_ns();pending=dict(source=t,sha=h,release_wall=release)
                worker.stdin.write(' '.join(row)+'\n');worker.stdin.flush()
                journal(dict(type='scan_released',source_ns=str(t),sensor_delivery_ns=str(n),release_wall_ns=str(release),source_cloud_sha256=h))
            if not booted and n>=boot:
                require(bridge.state_stamp==ref,'local bootstrap exact source');bp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(boot))));wait(lambda:got(f'init,{n}'),'local HF bootstrap');booted=True
        require(li==len(local) and booted,'local replay incomplete')
        if on:require(reg is not None and worker is not None and matcher_seeded and startup_release_wall is not None,'map replay incomplete')
        if on:
            worker.stdin.close();require(worker.wait(timeout=15)==0,'matcher failed');read_thread.join(timeout=5);require(not read_thread.is_alive(),'reader tail');drain()
        if pending is not None:
            require('result' in pending,'missing result tail');decisions['tail_withheld']+=1;journal(dict(type='map_decision',source_ns=str(pending['source']),receipt_wall_ns=str(pending['receipt_wall']),reason='tail_withheld',valid=pending['result']['accepted']=='1'));pending=None
        fp.publish(jsonmsg(dict(map_factors=len(delivered))));wait(lambda:got('finished'),'finish ack',10);require(proc.wait(timeout=10)==0,'native consumer failed')
        for kind in output:
            vals={int(row['stamp_ns']):[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')] for row in csv.DictReader((out/(kind+'.csv')).open())}
            wait(lambda:len(output[kind])==len(vals),'DDS output count');require(output[kind].keys()==vals.keys() and all(output[kind][n]==v for n,v in vals.items()),'DDS output payload')
        require(all(v==1 for v in acks.values()),'duplicate acknowledgements')
        require(not any('NavSatFix' in t or 'gnss' in k.lower() or 'rtk' in k.lower() for k,ts in driver.get_topic_names_and_types() for t in ts),'GNSS topic leak')
        write(out/'delivered.json',delivered);write(out/'transport.json',dict(arm=arm,imu_acked=len(imus),lio_acked=len(local),propagated=len(output['propagated']),optimized=len(output['optimized']),global_samples=len(output['map_world']),output_roundtrip_exact=True,registration_ns=str(reg) if on else None,startup_actual_available_source_ns=str(sensor_wall(int(receipt['approved_wall_ns']))) if on else None,decisions=dict(decisions),max_wall_lateness_s=max_late,p95_wall_lateness_s=float(np.percentile(lateness,95)),child_cpu_user_s=resource.getrusage(resource.RUSAGE_CHILDREN).ru_utime,child_cpu_system_s=resource.getrusage(resource.RUSAGE_CHILDREN).ru_stime,child_max_rss_kib=resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss,wall_s=(time.monotonic_ns()-start_ns)*1e-9,simultaneous_live_matcher=on,live_search=on,promotion=False))
    finally:
        if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        if worker is not None and worker.poll() is None:worker.terminate();worker.wait(timeout=10)
        if stproc is not None and stproc.poll() is None:stproc.terminate();stproc.wait(timeout=10)
        if read_thread is not None:read_thread.join(timeout=2)
        log.close();events.close();trace.close();err.close();ex.remove_node(bridge);ex.remove_node(driver);bridge.destroy_node();driver.destroy_node();ex.shutdown()
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--root',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path,required=True);p.add_argument('--matcher',type=pathlib.Path,required=True);p.add_argument('--arm',choices=['clean','map_off'],required=True);a=p.parse_args()
    rclpy.init()
    try:run(a.fixture,a.root,a.out/a.arm,a.exe,a.matcher,a.arm)
    finally:rclpy.shutdown()
if __name__=='__main__':main()
