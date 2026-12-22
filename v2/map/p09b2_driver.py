"""Native DDS replay of source-time graph feedback into fresh spatial ICP, with measured bounded logical delivery."""
import argparse,bisect,collections,csv,json,math,pathlib,subprocess,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from p08_prepare import check_manifest,read,write,sensor,request,first_alignment,require
from p09a_policy import spec as recovery_spec,decisions
from p09b2_live import LiveMatcher
HERE=pathlib.Path(__file__).resolve().parent
QOS=QoSProfile(depth=32)
def settime(h,n):h.sec=n//10**9;h.nanosec=n%10**9
def ns(h):return h.sec*10**9+h.nanosec
def msg(j):m=String();m.data=json.dumps(j,separators=(',',':'),allow_nan=False);return m
def odom(n,frame,p,is_map=False):
    m=Odometry();settime(m.header.stamp,n);m.header.frame_id=frame;m.child_frame_id='imu';v=m.pose.pose;v.position.x,v.position.y,v.position.z=p[:3];v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w=p[3:]
    if is_map:
        # Prior experiment's unqualified diagnostic covariance only, not claimed covariance.
        for i in range(6):m.pose.covariance[i*7]=.25 if i<3 else math.radians(10)**2
    return m
def run(base,mp,query,matcher,out,exe,arm,profile):
    req=request();prior=read(HERE/'a2c0c1-request.json');manifest=check_manifest(base);require(manifest['no_map'] and ((mp is None)==(arm=='gnss')),'map-only artifact isolation')
    s,local,imus=sensor(base);gn=read(base/'gnss-all.json');init=read(base/'motion-init.json');reg=int(init['delivery_ns']);origin=int(s['origin_ns']);boot=int(s['bootstrap_ns']);ref=int(s['bootstrap_source_ns']);ticks=[n for n,_ in imus]
    fixes=gn['rows'];expected=[x for x in fixes if int(x['source_ns'])>reg];require(len(expected)==init['post_registration_factor_count'],'fix count')
    require((arm=='gnss')==(mp is None)==(query is None)==(matcher is None),'map mode isolation')
    recovery=recovery_spec();policy=dict(recovery['profiles'][profile],gap_ns=recovery['gap_ns'],max_confirm_gap_ns=recovery['max_confirm_gap_ns'])
    decision=decisions(expected,profile);accepted=sum(x['accepted'] for x in decision)
    mapmeta=read(mp/'georef.json') if mp else {}
    lock=dict(bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),expected_imu_count=s['imu_count'],expected_native_lio_count=s['expected_native_lio_count'],max_lio_delivery_ns=s['max_lio_delivery_ns'],max_imu_tick_ns=s['max_imu_tick_ns'],gnss_enabled=True,map_enabled=bool(mp),expected_gnss_count=accepted,expected_gnss_input_count=len(expected),recovery_policy=policy,recovery_profile=profile,gnss_sigma_m=req['gnss_sigma_m'],gnss_huber=req['gnss_huber'],gnss_source_sha256=gn['source_sha256'],motion_init=init,promotion=False)
    if mp:lock.update({k:mapmeta[k] for k in ('enu_map','map_id','map_sha256')})
    out.mkdir(parents=True,exist_ok=True);write(out/'consumer-config.json',lock)
    prefix='/v2/p09b2/'+arm;driver=Node('driver_'+arm);ex=SingleThreadedExecutor();ex.add_node(driver)
    def pub(cls,name):return driver.create_publisher(cls,prefix+'/'+name,QOS)
    lp=pub(Odometry,'lio_state');ip=pub(Imu,'imu');bp=pub(String,'local_bootstrap');sp=pub(String,'seed');fp=pub(String,'finish');gp=pub(String,'gnss_enu')
    mpub=pub(Odometry,'pose_candidate') if mp else None;stpub=pub(String,'status') if mp else None
    publishers=[lp,ip,bp,sp,fp,gp]+([mpub,stpub] if mp else [])
    acks=collections.Counter();output={'propagated':{},'optimized':{},'enu_world':{}}
    def on_ack(m):acks[m.data]+=1;require(not m.data.startswith('reject,'),'unexpected consumer rejection '+m.data)
    def on_pose(m,kind):
        require(m.header.frame_id==('enu_ellipsoid' if kind=='enu_world' else 'hf_world'),'output frame');n=ns(m.header.stamp);require(kind!='enu_world' or n>=reg,'premature ENU output')
        v=m.pose;vals=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w];require(all(map(math.isfinite,vals)) and n not in output[kind],'pose payload');output[kind][n]=vals
    subs=[driver.create_subscription(String,prefix+'/ack',on_ack,QOS)]+[driver.create_subscription(PoseStamped,prefix+'/'+topic,lambda m,k=kind:on_pose(m,k),QOS) for kind,topic in [('propagated','fused_pose'),('optimized','optimized_pose'),('enu_world','enu_pose')]]
    log=(out/'native.log').open('w');proc=subprocess.Popen([str(exe.resolve()),arm,prefix,str(out.resolve()),str((out/'consumer-config.json').resolve())],stdout=log,stderr=subprocess.STDOUT)
    def wait(pred,why,timeout=5):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:
            require(proc.poll() is None or proc.returncode==0,'consumer exited; inspect native.log');ex.spin_once(timeout_sec=.002)
        require(pred(),why)
    def got(k):return acks[k]==1
    li=gi=0;booted=registered=False;max_late=0.;deliver=[];fix_deliver=[]
    live=LiveMatcher(arm,query,mp,matcher,out,ticks) if mp else None
    try:
        wait(lambda:all(p.get_subscription_count()==1 for p in publishers) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
        start=time.monotonic_ns()
        for index,(n,v) in enumerate(imus):
            target=start+n-origin;remaining=target-time.monotonic_ns()
            if remaining>0:time.sleep(remaining*1e-9)
            max_late=max(max_late,(time.monotonic_ns()-target)*1e-9)
            a=Imu();settime(a.header.stamp,n);a.header.frame_id='livox_imu';a.linear_acceleration.x,a.linear_acceleration.y,a.linear_acceleration.z=v[:3];a.angular_velocity.x,a.angular_velocity.y,a.angular_velocity.z=v[3:];ip.publish(a);wait(lambda:got(f'imu,{n}'),'IMU ack')
            # Deliver previously computed fresh observation at first actual IMU tick after measured worker cost.
            e=live.due(n) if live else None
            if e:
                t=int(e['source_ns']);r=e['native'];require(registered and t<=local[li-1][0] and n-t<=250000000,'map dispatch causality')
                v=[float(r[k]) for k in ('x','y','z','qx','qy','qz','qw')]
                mpub.publish(odom(t,'prior_map',v,True))
                stpub.publish(msg(dict(stamp_ns=str(t),reason='diagnostic_pose',hf_eligible=False,source_cloud_sha256=e['scan_sha256'],map_id=mapmeta['map_id'],map_sha256=mapmeta['map_sha256'])))
                wait(lambda:got(f'status,{t},diagnostic_pose') and got(f'map,{t}'),'fresh map DDS transport');deliver.append([str(t),str(n)])
            while li<len(local) and local[li][0]+50000000<=n:
                t,p=local[li];li+=1;lp.publish(odom(t,'lio_world',p));wait(lambda:got(f'lio,{t}'),'LIO ack')
            if not booted and n>=boot:
                require(local[li-1][0]==ref,'local startup');bp.publish(msg(dict(source_ns=str(ref),approval_ns=str(boot))));wait(lambda:got(f'init,{n}'),'init ack');booted=True
            # Job release follows actual matching LIO arrival; gate sees only earlier fixed arrivals.
            if registered and live:live.release(n,output['enu_world'],wait)
            # Buffer actual arrived GNSS data for startup. Only subsequent source timestamps become factors.
            while gi<len(fixes) and int(fixes[gi]['delivery_ns'])<=n:
                e=fixes[gi];gi+=1;t=int(e['source_ns']);require(n==int(e['delivery_ns']),'exact GNSS delivery')
                if live:live.ingest(e)
                if t>reg:
                    require(registered,'no GNSS factor before motion alignment');gp.publish(msg(dict(e,source_sha256=gn['source_sha256'])));wait(lambda:got(f'gnss,{t}'),'GNSS ack');fix_deliver.append([str(t),str(n)])
            if not registered and n>=reg:
                require(booted and n==reg and li>0,'motion registration release')
                # Independently reconstruct first passing certificate from only actually delivered prefixes.
                actual=first_alignment(local[:li],fixes[:gi],ticks[:index+1],boot,req['motion_init'],np.array(prior['antenna_in_imu_m']))
                for k in ('delivery_ns','last_source_ns','last_lio_source_ns','pairs','train_pairs','holdout_pairs'):require(actual[k]==init[k],'motion certificate '+k)
                require(np.allclose(actual['enu_hf'],init['enu_hf'],atol=1e-10,rtol=0),'causal motion transform')
                sp.publish(msg(init));wait(lambda:got(f'registered,{n}'),'native motion registration');registered=True
        require(li==len(local) and gi==len(fixes) and booted and registered and len(fix_deliver)==len(expected),'full dispatch')
        if live:live.finish();require(deliver==live.delivered,'actual map dispatch witness')
        mi=len(deliver)
        fp.publish(msg(dict(map_factors=mi,gnss_factors=accepted)));wait(lambda:got('finished'),'finish',10);require(proc.wait(timeout=10)==0,'consumer failed')
        for kind in output:
            vals={int(row['stamp_ns']):[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')] for row in csv.DictReader((out/(kind+'.csv')).open())}
            wait(lambda:len(vals)==len(output[kind]),'DDS count');require(vals==output[kind],'DDS payload exact')
        require(all(c==1 for c in acks.values()),'duplicate acks')
        topics=driver.get_topic_names_and_types();require(bool(mp)==any(k==prefix+'/pose_candidate' for k,_ in topics),'map-free topic isolation')
        write(out/'transport.json',dict(arm=arm,imu_acked=len(imus),lio_acked=len(local),map_acked=mi,gnss_acked=len(fix_deliver),gnss_accepted=accepted,recovery_profile=profile,output_roundtrip_exact=True,propagated=len(output['propagated']),optimized=len(output['optimized']),global_samples=len(output['enu_world']),wall_s=(time.monotonic_ns()-start)*1e-9,max_wall_lateness_s=max_late,causal_motion_certificate_recomputed=True,live_matcher=bool(live),logical_measured_map_delay=bool(live),hard_realtime_qualified=False,controlled_gnss_delay_ns=req['delay_ns'],promotion=False))
        write(out/'delivery-receipt.json',dict(map=deliver,gnss=fix_deliver))
    finally:
        if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        if live:live.close()
        log.close();ex.remove_node(driver);driver.destroy_node();ex.shutdown()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--base',type=pathlib.Path,required=True);p.add_argument('--map',type=pathlib.Path);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path,required=True);p.add_argument('--query',type=pathlib.Path);p.add_argument('--matcher',type=pathlib.Path);p.add_argument('--arm',choices=['gnss','full','light'],required=True);p.add_argument('--profile',choices=['nominal','ramp3','ramp8'],required=True);a=p.parse_args();rclpy.init()
    try:run(a.base,a.map,a.query,a.matcher,a.out/a.arm,a.exe,a.arm,a.profile)
    finally:rclpy.shutdown()
