"""Paired real DDS/HF replay; historical actual map dispatch, controlled sidecar fix dispatch."""
import argparse,collections,csv,json,math,pathlib,subprocess,time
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
from c0a_prepare import read,write,digest,REQ as GATE
from map_bridge_gate import require
HERE=pathlib.Path(__file__).resolve().parent
def run(inp,out,exe,arm):
    req=read(HERE/'a2c0c1-request.json');manifest=read(inp/'fixture-manifest.json')
    for f,h in manifest['files'].items():require(digest((inp/f).read_bytes())==h,'fixture hash '+f)
    require(not manifest['query_truth_read'],'no reference fixture')
    joint=arm=='joint';s=read(inp/'sensor/live-receipt.json');m=read(inp/'map-replay.json');g=read(inp/'georef.json')
    fixes=read(inp/'gnss.json')['rows'] if joint else []
    require(g['qualified'] and not g['query_fit'] and not g['checkpoint_fit'],'independent georegistration')
    local={int(l.split()[0]):list(map(float,l.split()[1:])) for l in (inp/'sensor/local.txt').read_text().splitlines()}
    imus=[(int(l.split()[0]),list(map(float,l.split()[1:]))) for l in (inp/'sensor/imu.txt').read_text().splitlines()]
    origin=int(s['origin_ns']);ref=int(s['bootstrap_source_ns']);boot=int(s['bootstrap_ns']);reg=int(m['registration']['source_ns']);approval=int(m['registration']['actual_available_source_ns'])
    require(len(local)==s['local_count'] and len(imus)==s['imu_count'] and imus[0][0]==origin,'source counts')
    maps=m['maps'];require(len(maps)==manifest['map_count'] and len(fixes)==(manifest['gnss_count'] if joint else 0),'factor counts')
    config=read(GATE);T=np.array(g['T_enu_map']);enu_map=np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_quat()].tolist()
    require(g['map_sha256']==config['map_sha256'],'map registration identity')
    lock=dict(config,bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),expected_imu_count=s['imu_count'],expected_native_lio_count=s['expected_native_lio_count'],max_lio_delivery_ns=s['max_lio_delivery_ns'],max_imu_tick_ns=s['max_imu_tick_ns'],gnss_enabled=joint,expected_gnss_count=len(fixes),gnss_sigma_m=req['gnss_sigma_m'],gnss_huber=req['gnss_huber'],gnss_source_sha256=req['sidecar_seq2']['sha256'],enu_map=enu_map)
    out.mkdir(parents=True,exist_ok=True);write(out/'consumer-config.json',lock)
    prefix='/v2/map_c0c1/'+arm;bridge=HistoryBridge(prefix,config);driver=Node('driver_'+arm);ex=SingleThreadedExecutor();ex.add_node(bridge);ex.add_node(driver)
    clock=driver.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    lp=driver.create_publisher(Odometry,prefix+'/lio_state',QOS);ip=driver.create_publisher(Imu,prefix+'/imu',QOS);rp=driver.create_publisher(String,prefix+'/record',QOS);ap=driver.create_publisher(String,prefix+'/approval',QOS);bp=driver.create_publisher(String,prefix+'/local_bootstrap',QOS);sp=driver.create_publisher(String,prefix+'/seed',QOS);fp=driver.create_publisher(String,prefix+'/finish',QOS)
    gp=driver.create_publisher(String,prefix+'/gnss_enu',QOS) if joint else None
    acks=collections.Counter();output={'propagated':{},'optimized':{},'map_world':{}}
    def on_ack(m):
        acks[m.data]+=1;require(not m.data.startswith('reject,'),'unexpected consumer rejection '+m.data)
    def on_pose(m,kind):
        require(m.header.frame_id==('prior_map' if kind=='map_world' else 'hf_world'),'output frame');n=ns(m.header.stamp);require(kind!='map_world' or n>=reg,'premature map output')
        v=m.pose;vals=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w]
        require(all(map(math.isfinite,vals)) and n not in output[kind],'pose payload');output[kind][n]=vals
    subs=[driver.create_subscription(String,prefix+'/ack',on_ack,QOS),driver.create_subscription(PoseStamped,prefix+'/fused_pose',lambda m:on_pose(m,'propagated'),QOS),driver.create_subscription(PoseStamped,prefix+'/optimized_pose',lambda m:on_pose(m,'optimized'),QOS),driver.create_subscription(PoseStamped,prefix+'/map_pose',lambda m:on_pose(m,'map_world'),QOS)]
    log=(out/'native.log').open('w');proc=subprocess.Popen([str(exe.resolve()),arm,prefix,str(out.resolve()),str((out/'consumer-config.json').resolve())],stdout=log,stderr=subprocess.STDOUT)
    def wait(pred,why,timeout=5):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:
            require(proc.poll() is None or proc.returncode==0,'consumer exited; inspect native.log');ex.spin_once(timeout_sec=.002)
        require(pred(),why)
    def got(k):return acks[k]==1
    def advance(n):
        c=Clock();set_time(c.clock,n);end=time.monotonic()+4
        while bridge.get_clock().now().nanoseconds!=n and time.monotonic()<end:
            clock.publish(c);ex.spin_once(timeout_sec=.002)
        require(bridge.get_clock().now().nanoseconds==n,'clock timeout')
    lrows=list(local.items());li=mi=gi=0;booted=registered=False;max_late=0.;deliver=[];fix_deliver=[]
    try:
        wait(lambda:ip.get_subscription_count()==1 and lp.get_subscription_count()==2 and all(p.get_subscription_count()>=1 for p in (clock,rp,ap,bp,sp,fp,bridge.pose_pub,bridge.status_pub)) and (not joint or gp.get_subscription_count()==1) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
        start=time.monotonic_ns()
        for n,v in imus:
            target=start+n-origin;remaining=target-time.monotonic_ns()
            if remaining>0:time.sleep(remaining*1e-9)
            max_late=max(max_late,(time.monotonic_ns()-target)*1e-9)
            a=Imu();set_time(a.header.stamp,n);a.header.frame_id='livox_imu';a.linear_acceleration.x,a.linear_acceleration.y,a.linear_acceleration.z=v[:3];a.angular_velocity.x,a.angular_velocity.y,a.angular_velocity.z=v[3:];ip.publish(a);wait(lambda:got(f'imu,{n}'),'IMU ack')
            # Same event ordering as C2 for map-before-new-LIO on a shared tick.
            while mi<len(maps) and int(maps[mi]['delivery_ns'])<=n:
                e=maps[mi];mi+=1;t=int(e['source_ns']);require(registered and n==int(e['delivery_ns']) and bridge.state_stamp==int(e['latest_lio_ns']) and t in bridge.history,'actual C2 source history')
                advance(n);rp.publish(jsonmsg(e['record']));wait(lambda:got(f'status,{t},diagnostic_pose') and got(f'map,{t}'),'map transport');deliver.append([str(t),str(n)])
            if not registered and n>=approval:
                require(booted and n==reg,'exact measured C2 approval tick');advance(n)
                ap.publish(jsonmsg(dict(receipt=m['approval'],input_end_ns=ref)));wait(lambda:bridge.gate.approved_at==n,'bridge registration')
                sp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(approval),map_id=config['map_id'],map_sha256=config['map_sha256'],seed_sha256=m['approval']['approved_seed_sha256'],diagnostic_only=True,map_odom=m['registration']['map_odom'],map_imu=m['registration']['map_imu'])))
                wait(lambda:got(f'registered,{n}'),'native registration');registered=True
            while li<len(lrows) and lrows[li][0]+50000000<=n:
                t,p=lrows[li];li+=1;lp.publish(odom(t,'lio_world','imu',p[:3],p[3:]));wait(lambda:got(f'lio,{t}') and bridge.state_stamp==t,'LIO ack')
            if not booted and n>=boot:
                require(bridge.state_stamp==ref,'local bootstrap');bp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(boot))));wait(lambda:got(f'init,{n}'),'init ack');booted=True
            while gi<len(fixes) and int(fixes[gi]['delivery_ns'])<=n:
                e=fixes[gi];gi+=1;t=int(e['source_ns']);require(registered and n==int(e['delivery_ns']),'exact GNSS delivery')
                gp.publish(jsonmsg(dict(e,source_sha256=req['sidecar_seq2']['sha256'])));wait(lambda:got(f'gnss,{t}'),'GNSS ack');fix_deliver.append([str(t),str(n)])
        require(li==len(local) and mi==len(maps) and gi==len(fixes) and booted and registered,'complete dispatch')
        fp.publish(jsonmsg(dict(map_factors=mi,gnss_factors=gi)));wait(lambda:got('finished'),'finish',10);require(proc.wait(timeout=10)==0,'consumer failed')
        for kind in output:
            vals={int(row['stamp_ns']):[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')] for row in csv.DictReader((out/(kind+'.csv')).open())}
            wait(lambda:len(vals)==len(output[kind]),'DDS count');require(vals==output[kind],'DDS payload exact')
        require(all(c==1 for c in acks.values()),'duplicate acks')
        topics=driver.get_topic_names_and_types();require(not any('NavSatFix' in t for _,types in topics for t in types),'not bag NavSatFix replay')
        require(joint==any(k==prefix+'/gnss_enu' for k,_ in topics),'GNSS baseline isolation')
        write(out/'transport.json',dict(arm=arm,imu_acked=len(imus),lio_acked=len(local),map_acked=mi,gnss_acked=gi,output_roundtrip_exact=True,propagated=len(output['propagated']),optimized=len(output['optimized']),global_samples=len(output['map_world']),wall_s=(time.monotonic_ns()-start)*1e-9,max_wall_lateness_s=max_late,measured_map_dispatch_replay=True,controlled_gnss_delay_ns=req['gnss_delivery_delay_ns'],live_matcher=False,promotion=False))
        write(out/'delivery-receipt.json',dict(map=deliver,gnss=fix_deliver))
    finally:
        if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        log.close();ex.remove_node(bridge);ex.remove_node(driver);bridge.destroy_node();driver.destroy_node();ex.shutdown()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path,required=True);p.add_argument('--arm',choices=['clean','joint'],required=True);a=p.parse_args();rclpy.init()
    try:run(a.fixture,a.out/a.arm,a.exe,a.arm)
    finally:rclpy.shutdown()
