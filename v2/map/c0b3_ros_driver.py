"""DDS replay driver only. HF consumer sees ROS inputs, never opens sensor/trajectory tape.
Ack-based simulated scheduling at 1x; actual wall time reported, not production latency.
"""
import argparse,collections,copy,csv,json,math,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from ros_map_bridge import Bridge,QOS,odom,set_time,ns,jsonmsg
from map_bridge_gate import require,stamp,covariance
from c0a_prepare import read,write,REQ
HERE=Path(__file__).resolve().parent
def run(arm,inp,out,exe,config):
    prefix='/v2/map_c0b3/'+arm;r=read(config);req=read(HERE/'a2c0b3-request.json')
    s=read(inp/'source-receipt.json');approval=int(s['approval_time_ns']);seed_n=int(s['approval_source_ns'])
    startup=read(inp/'startup.json');local={}
    for l in (inp/'local.txt').read_text().splitlines():
        n,*v=l.split();local[int(n)]=list(map(float,v))
    imus=[]
    for l in (inp/'imu.txt').read_text().splitlines():
        n,*v=l.split();imus.append((int(n),list(map(float,v))))
    records={}
    for l in (inp/'records.jsonl').read_text().splitlines():
        x=json.loads(l)
        if x['arm']==('drop' if arm=='drop' else 'clean'):
            rec=x['record'];n=stamp(rec['stamp_ns'])
            if arm!='map_off' or n<=seed_n:records[n]=rec
    bridge=Bridge(prefix,r,enable_diagnostic=True);driver=Node('driver_'+arm);ex=SingleThreadedExecutor();ex.add_node(bridge);ex.add_node(driver)
    clock=driver.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    lp=driver.create_publisher(Odometry,prefix+'/lio_state',QOS);ip=driver.create_publisher(Imu,prefix+'/imu',QOS)
    rp=driver.create_publisher(String,prefix+'/record',QOS);ap=driver.create_publisher(String,prefix+'/approval',QOS)
    sp=driver.create_publisher(String,prefix+'/seed',QOS);fp=driver.create_publisher(String,prefix+'/finish',QOS)
    inject=driver.create_publisher(Odometry,prefix+'/pose_candidate',QOS)
    acks=collections.Counter();rejects=[];output={'propagated':{},'optimized':{}}
    def on_ack(m):
        acks[m.data]+=1
        if m.data.startswith('reject,'):rejects.append(m.data.split(',')[2])
    def on_pose(m,kind):
        require(m.header.frame_id=='prior_map','output frame');n=ns(m.header.stamp)
        v=m.pose;vals=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w]
        require(all(map(math.isfinite,vals)) and n not in output[kind],'DDS output data')
        output[kind][n]=vals
    subs=[driver.create_subscription(String,prefix+'/ack',on_ack,QOS),
          driver.create_subscription(PoseStamped,prefix+'/fused_pose',lambda m:on_pose(m,'propagated'),QOS),
          driver.create_subscription(PoseStamped,prefix+'/optimized_pose',lambda m:on_pose(m,'optimized'),QOS)]
    out.mkdir(parents=True,exist_ok=True)
    log=(out/'native.log').open('w')
    proc=subprocess.Popen([str(exe.resolve()),arm,prefix,str(out.resolve()),str(config.resolve())],stdout=log,stderr=subprocess.STDOUT)
    def wait(pred,why,timeout=5):
        end=time.monotonic()+timeout
        while not pred() and time.monotonic()<end:
            require(proc.poll() is None or proc.returncode==0,'consumer exited; inspect native.log')
            ex.spin_once(timeout_sec=.002)
        require(pred(),why)
    def got(key):return acks[key]==1
    def advance(n):
        m=Clock();set_time(m.clock,n);end=time.monotonic()+4
        while bridge.get_clock().now().nanoseconds!=n and time.monotonic()<end:
            clock.publish(m);ex.spin_once(timeout_sec=.002)
        require(bridge.get_clock().now().nanoseconds==n,'clock timeout')
    statuses=collections.Counter();lrows=list(local.items());li=0;approved=False;tested=False;unpaired=False;unpaired_n=None
    try:
        wait(lambda:ip.get_subscription_count()==1 and lp.get_subscription_count()==2 and all(p.get_subscription_count()>=1 for p in (clock,rp,ap,sp,fp,bridge.pose_pub,bridge.status_pub,inject)) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
        start=time.monotonic();max_late=0.
        for n,v in imus:
            target=start+(n-imus[0][0])*1e-9
            if target>time.monotonic():time.sleep(target-time.monotonic())
            max_late=max(max_late,time.monotonic()-target)
            m=Imu();set_time(m.header.stamp,n);m.header.frame_id='livox_imu'
            m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z=v[:3]
            m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z=v[3:]
            ip.publish(m);wait(lambda:got(f'imu,{n}'),'IMU ack')
            while li<len(lrows) and lrows[li][0]+50000000<=n:
                t,p=lrows[li];li+=1
                lp.publish(odom(t,'lio_world','imu',p[:3],p[3:]))
                wait(lambda:got(f'lio,{t}') and bridge.state_stamp==t,'LIO ack')
                if unpaired_n is not None:
                    wait(lambda:got(f'reject,{unpaired_n},unpaired'),'unpaired rejection');unpaired_n=None
                if t in records:
                    rec=records[t];advance(n);rp.publish(jsonmsg(rec))
                    why='startup_withheld' if t<=seed_n else ('diagnostic_pose' if rec['observation_valid'] else 'matcher_rejected')
                    wait(lambda:got(f'status,{t},{why}'),'status ack')
                    statuses[why]+=1
                    if why=='diagnostic_pose':
                        wait(lambda:got(f'map,{t}'),'map factor callback ack')
                        if arm=='clean' and not tested:
                            tested=True;vmap=rec['measurement'];good=odom(t,'prior_map','imu',vmap['position_m'],vmap['orientation_xyzw'],covariance(r['policy']))
                            bad=copy.deepcopy(good);bad.header.frame_id='enu';inject.publish(bad);wait(lambda:got(f'reject,{t},frame'),'frame negative')
                            bad=copy.deepcopy(good);bad.pose.covariance[0]=999.;inject.publish(bad);wait(lambda:got(f'reject,{t},covariance'),'cov negative')
                            bad=copy.deepcopy(good);set_time(bad.header.stamp,n+1000000000);inject.publish(bad);wait(lambda:got(f'reject,{n+1000000000},future'),'future negative')
                            bad=copy.deepcopy(good);set_time(bad.header.stamp,n-1000000000);inject.publish(bad);wait(lambda:got(f'reject,{n-1000000000},stale'),'stale negative')
                            inject.publish(good);wait(lambda:got(f'reject,{t},duplicate'),'dup negative')
                elif arm=='clean' and approved and tested and not unpaired and t>seed_n:
                    unpaired=True;unpaired_n=t
                    inject.publish(odom(t,'prior_map','imu',p[:3],p[3:],covariance(r['policy'])))
            if not approved and n>=approval:
                require(bridge.state_stamp==seed_n,'startup state receipt')
                advance(n);ap.publish(jsonmsg(startup));wait(lambda:bridge.gate.approved_at==n,'bridge approval')
                sp.publish(jsonmsg(dict(source_ns=str(seed_n),approval_ns=str(approval),map_id=r['map_id'],map_sha256=r['map_sha256'],seed_sha256=r['startup_seed_sha256'],diagnostic_only=True,map_odom=s['seed_map_odom'],map_imu=s['seed_map_imu'])))
                wait(lambda:got(f'init,{n}'),'native HF approval');approved=True
        elapsed=time.monotonic()-start
        require(li==len(local) and approved and unpaired_n is None,'source delivery incomplete')
        fp.publish(String(data='finish'));wait(lambda:got('finished'),'finish ack',10)
        require(proc.wait(timeout=10)==0,'native consumer failed')
        for kind in output:
            vals={int(row['stamp_ns']):[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')] for row in csv.DictReader((out/(kind+'.csv')).open())}
            wait(lambda:len(output[kind])==len(vals),'DDS output count')
            require(output[kind].keys()==vals.keys() and all(output[kind][n]==v for n,v in vals.items()),'DDS output differs from native state')
        require(all(v==1 for v in acks.values()),'duplicate acknowledgements')
        expected=({'startup_withheld':5} if arm=='map_off' else {'startup_withheld':5,'diagnostic_pose':54} if arm=='clean' else {'startup_withheld':5,'diagnostic_pose':44,'matcher_rejected':10})
        require(dict(statuses)==expected,'status counts')
        require(sorted(rejects)==sorted(req['expected_negative_rejections'] if arm=='clean' else []),'unexpected negative rejection')
        graph_topics=driver.get_topic_names_and_types()
        require(not any('NavSatFix' in t or 'gnss' in k.lower() or 'rtk' in k.lower() for k,ts in graph_topics for t in ts),'GNSS topic leak')
        result=dict(arm=arm,imu_acked=len(imus),lio_acked=len(local),statuses=dict(statuses),negative_rejections=rejects,output_roundtrip_exact=True,propagated=len(output['propagated']),optimized=len(output['optimized']),wall_replay_s=elapsed,max_wall_lateness_s=max_late,simulated_approval=True,promotion=False)
        write(out/'transport.json',result);print(json.dumps(result),flush=True)
    finally:
        if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        log.close()
        ex.remove_node(bridge);ex.remove_node(driver);bridge.destroy_node();driver.destroy_node();ex.shutdown()
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--exe',type=Path,required=True);p.add_argument('--arm',required=True);a=p.parse_args()
    rclpy.init()
    try:run(a.arm,a.fixture,a.out/a.arm,a.exe,REQ)
    finally:rclpy.shutdown()
if __name__=='__main__':main()
