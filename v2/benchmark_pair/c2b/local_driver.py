"""Actual DDS LIO+IMU/HF run with no GNSS or map publishers/subscribers."""
import argparse,collections,csv,pathlib,subprocess,time,sys,math
HERE=pathlib.Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'map'))
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from p09b2_driver import QOS,settime,ns,msg,odom
from p08_prepare import check_manifest,sensor,request,read,write,require
from p09a_policy import spec
def run(base,out,exe):
    manifest=check_manifest(base);require(all(k.startswith('sensor/') for k in manifest['files']),'physical source isolation')
    s,l,imus=sensor(base);origin=int(s['origin_ns']);boot=int(s['bootstrap_ns']);ref=int(s['bootstrap_source_ns'])
    r=request();rec=spec();policy=dict(rec['profiles']['ramp3'],gap_ns=rec['gap_ns'],max_confirm_gap_ns=rec['max_confirm_gap_ns'])
    lock=dict(bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),expected_imu_count=s['imu_count'],expected_native_lio_count=s['expected_native_lio_count'],max_lio_delivery_ns=s['max_lio_delivery_ns'],max_imu_tick_ns=s['max_imu_tick_ns'],gnss_enabled=False,map_enabled=False,expected_gnss_count=0,expected_gnss_input_count=0,recovery_policy=policy,recovery_profile='ramp3',gnss_sigma_m=r['gnss_sigma_m'],gnss_huber=r['gnss_huber'],motion_init={},promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'consumer-config.json',lock)
    prefix='/v2/p09b2/gnss';node=Node('local_only_driver');ex=SingleThreadedExecutor();ex.add_node(node)
    def pub(c,n):return node.create_publisher(c,prefix+'/'+n,QOS)
    lp,ip,bp,fp=pub(Odometry,'lio_state'),pub(Imu,'imu'),pub(String,'local_bootstrap'),pub(String,'finish')
    counts=collections.Counter();outputs={k:{} for k in ('propagated','optimized','enu_world')}
    def ack(m):counts[m.data]+=1;require(not m.data.startswith('reject,'),'unexpected rejection')
    def pose(m,k):
        require(k!='enu_world' and m.header.frame_id=='hf_world','local-only global publication forbidden')
        n=ns(m.header.stamp);v=m.pose;a=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w];require(n not in outputs[k] and all(map(math.isfinite,a)),'valid DDS state');outputs[k][n]=a
    subs=[node.create_subscription(String,prefix+'/ack',ack,QOS)]+[node.create_subscription(PoseStamped,prefix+'/'+topic,lambda m,k=k:pose(m,k),QOS) for k,topic in [('propagated','fused_pose'),('optimized','optimized_pose'),('enu_world','enu_pose')]]
    f=(out/'native.log').open('w');p=subprocess.Popen([str(exe.resolve()),'gnss',prefix,str(out.resolve()),str((out/'consumer-config.json').resolve())],stdout=f,stderr=subprocess.STDOUT)
    def wait(pred,why,timeout=5):
        stop=time.monotonic()+timeout
        while not pred() and time.monotonic()<stop:
            require(p.poll() is None or p.returncode==0,'consumer exited '+why);ex.spin_once(timeout_sec=.002)
        require(pred(),why)
    def got(k):return counts[k]==1
    i=0;booted=False
    try:
        wait(lambda:all(x.get_subscription_count()==1 for x in (lp,ip,bp,fp)) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
        topics={x for x,_ in node.get_topic_names_and_types()};require(not any(prefix+'/'+x in topics for x in ('seed','gnss_enu','pose_candidate','status')),'no GNSS/map subscriptions')
        st=time.monotonic_ns()
        for n,v in imus:
            dt=st+n-origin-time.monotonic_ns()
            if dt>0:time.sleep(dt/1e9)
            a=Imu();settime(a.header.stamp,n);a.header.frame_id='livox_imu';a.linear_acceleration.x,a.linear_acceleration.y,a.linear_acceleration.z=v[:3];a.angular_velocity.x,a.angular_velocity.y,a.angular_velocity.z=v[3:];ip.publish(a);wait(lambda:got(f'imu,{n}'),'IMU ack')
            while i<len(l) and l[i][0]+50000000<=n:
                t,pp=l[i];i+=1;lp.publish(odom(t,'lio_world',pp));wait(lambda:got(f'lio,{t}'),'LIO ack')
            if not booted and n>=boot:
                require(l[i-1][0]==ref,'local startup input');bp.publish(msg(dict(source_ns=str(ref),approval_ns=str(boot))));wait(lambda:got(f'init,{n}'),'bootstrap');booted=True
        require(booted and i==len(l),'local full dispatch')
        fp.publish(msg(dict(map_factors=0,gnss_factors=0)));wait(lambda:got('finished'),'finish',10);require(p.wait(timeout=10)==0,'consumer exit')
        for k,a in outputs.items():
            expected={int(x['stamp_ns']):[float(x[v]) for v in ('x','y','z','qx','qy','qz','qw')] for x in csv.DictReader((out/(k+'.csv')).open())}
            wait(lambda:len(a)==len(expected),'DDS counts');require(a==expected,'DDS exact state')
        require(all(v==1 for v in counts.values()) and not outputs['enu_world'],'DDS no global or duplicate')
        write(out/'transport.json',dict(imu_acked=len(imus),lio_acked=i,gnss_acked=0,map_acked=0,global_samples=0,propagated=len(outputs['propagated']),optimized=len(outputs['optimized']),output_roundtrip_exact=True,no_gnss_or_map_endpoints=True,promotion=False))
    finally:
        if p.poll() is None:p.terminate();p.wait(timeout=10)
        f.close();ex.remove_node(node);node.destroy_node();ex.shutdown()
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--base',type=pathlib.Path,required=True);p.add_argument('--out',type=pathlib.Path,required=True);p.add_argument('--exe',type=pathlib.Path,required=True);a=p.parse_args()
    rclpy.init()
    try:run(a.base,a.out,a.exe)
    finally:rclpy.shutdown()
