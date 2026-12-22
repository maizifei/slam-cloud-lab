"""Measured-receipt replay over real DDS; source timestamps retained, no live matcher or simulated 50ms map delivery."""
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
from c0a_prepare import read,write,REQ as GATE
HERE=Path(__file__).resolve().parent

class HistoryBridge(Bridge):
    """Keep exact local-state stamp membership, never substitute latest state for delayed candidate."""
    def __init__(self,prefix,config):
        super().__init__(prefix,config,enable_diagnostic=True)
        self.history=collections.deque(maxlen=20)
    def local(self,m):
        super().local(m);self.history.append(self.state_stamp)
    def record(self,m):
        r=json.loads(m.data);now=self.get_clock().now().nanoseconds;n=stamp(r['stamp_ns'])
        while self.history and now-self.history[0]>250000000:self.history.popleft()
        v=self.gate.process(r,now,n if n in self.history else None)
        if v['pose'] is not None:
            p=v['pose'];self.pose_pub.publish(odom(n,self.gate.c['parent_frame'],self.gate.c['child_frame'],p['position_m'],p['orientation_xyzw'],p['covariance_6x6']))
        del v['pose'];self.status_pub.publish(jsonmsg(v))

def run(arm,inp,out,exe):
    config=read(GATE);req=read(HERE/'a2c0b3delay-request.json');s=read(inp/'timed-receipt.json');base=read(inp/'source-receipt.json');startup=read(inp/'startup.json')
    boot=int(s['bootstrap_ns']);ref=int(s['bootstrap_source_ns']);approval=int(s['actual_approval_lower_bound_ns']);reg=int(s['registration_tick_ns'])
    local={}
    for l in (inp/'local.txt').read_text().splitlines():
        n,*v=l.split();local[int(n)]=list(map(float,v))
    imus=[]
    for l in (inp/'imu.txt').read_text().splitlines():
        n,*v=l.split();imus.append((int(n),list(map(float,v))))
    events=[json.loads(l) for l in (inp/(arm+'-timed.jsonl')).read_text().splitlines()]
    event_stamps={int(x['source_ns']) for x in events}
    require(len(events)==s['arms'][arm]['events'],'event count')
    out.mkdir(parents=True,exist_ok=True)
    lock=dict(config,bootstrap_ns=str(boot),bootstrap_source_ns=str(ref),actual_approval_lower_bound_ns=str(approval),arms=req['arms'])
    config_path=out/'consumer-config.json';write(config_path,lock)
    prefix='/v2/map_c0b3delay/'+arm
    bridge=HistoryBridge(prefix,config);driver=Node('driver_'+arm);ex=SingleThreadedExecutor();ex.add_node(bridge);ex.add_node(driver)
    clock=driver.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    lp=driver.create_publisher(Odometry,prefix+'/lio_state',QOS);ip=driver.create_publisher(Imu,prefix+'/imu',QOS)
    rp=driver.create_publisher(String,prefix+'/record',QOS);ap=driver.create_publisher(String,prefix+'/approval',QOS)
    bp=driver.create_publisher(String,prefix+'/local_bootstrap',QOS);sp=driver.create_publisher(String,prefix+'/seed',QOS);fp=driver.create_publisher(String,prefix+'/finish',QOS)
    inject=driver.create_publisher(Odometry,prefix+'/pose_candidate',QOS)
    acks=collections.Counter();rejects=[];output={'propagated':{},'optimized':{},'map_world':{}}
    def on_ack(m):
        acks[m.data]+=1
        if m.data.startswith('reject,'):rejects.append(m.data.split(',')[2])
    def on_pose(m,kind):
        require(m.header.frame_id==('prior_map' if kind=='map_world' else 'hf_world'),'output frame');n=ns(m.header.stamp)
        require(kind!='map_world' or n>=reg,'premature global DDS output')
        v=m.pose;vals=[v.position.x,v.position.y,v.position.z,v.orientation.x,v.orientation.y,v.orientation.z,v.orientation.w]
        require(all(map(math.isfinite,vals)) and n not in output[kind],'DDS output data')
        output[kind][n]=vals
    subs=[driver.create_subscription(String,prefix+'/ack',on_ack,QOS),
          driver.create_subscription(PoseStamped,prefix+'/fused_pose',lambda m:on_pose(m,'propagated'),QOS),
          driver.create_subscription(PoseStamped,prefix+'/optimized_pose',lambda m:on_pose(m,'optimized'),QOS),
          driver.create_subscription(PoseStamped,prefix+'/map_pose',lambda m:on_pose(m,'map_world'),QOS)]
    log=(out/'native.log').open('w')
    proc=subprocess.Popen([str(exe.resolve()),arm,prefix,str(out.resolve()),str(config_path.resolve())],stdout=log,stderr=subprocess.STDOUT)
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
    statuses=collections.Counter();lrows=list(local.items());li=ei=0;booted=registered=tested=False;unpaired_n=None
    deliveries=[]
    try:
        wait(lambda:ip.get_subscription_count()==1 and lp.get_subscription_count()==2 and all(p.get_subscription_count()>=1 for p in (clock,rp,ap,bp,sp,fp,bridge.pose_pub,bridge.status_pub,inject)) and all(x.get_publisher_count()>=1 for x in subs),'DDS endpoints',30)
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
                if arm=='clean' and registered and tested and unpaired_n is None and t not in event_stamps and t>int(s['arms']['clean']['factor_stamps'][0]):
                    # A valid history stamp but no paired diagnostic status. Must expire by IMU clock.
                    unpaired_n=t;inject.publish(odom(t,'prior_map','imu',p[:3],p[3:],covariance(config['policy'])))
            if not booted and n>=boot:
                require(bridge.state_stamp==ref,'local bootstrap exact source')
                bp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(boot))))
                wait(lambda:got(f'init,{n}'),'local HF bootstrap');booted=True
            if not registered and n>=approval:
                require(booted and n==reg,'late approval clock')
                advance(n);ap.publish(jsonmsg(startup));wait(lambda:bridge.gate.approved_at==n,'bridge late approval')
                sp.publish(jsonmsg(dict(source_ns=str(ref),approval_ns=str(approval),map_id=config['map_id'],map_sha256=config['map_sha256'],seed_sha256=config['startup_seed_sha256'],diagnostic_only=True,map_odom=base['seed_map_odom'],map_imu=base['seed_map_imu'])))
                wait(lambda:got(f'registered,{n}'),'native registration');registered=True
                if arm=='clean':
                    t=bridge.state_stamp;v=local[t]
                    require(t<=reg and 0<=n-t<=req['max_age_ns'],'preapproval negative history')
                    inject.publish(odom(t,'prior_map','imu',v[:3],v[3:],covariance(config['policy'])))
                    wait(lambda:got(f'reject,{t},gate'),'preapproval source negative')

            while ei<len(events) and int(events[ei]['delivery_tick_ns'])<=n:
                x=events[ei];ei+=1;t=int(x['source_ns']);rec=x['record'];why=x['expected_status']
                require(n==int(x['delivery_tick_ns']) and n>=int(x['measured_receipt_ns']) and t in bridge.history,'measured receipt scheduling')
                advance(n);rp.publish(jsonmsg(rec));wait(lambda:got(f'status,{t},{why}'),'status ack')
                statuses[why]+=1
                if why=='diagnostic_pose':
                    require(registered and t>reg,'post approval source')
                    wait(lambda:got(f'map,{t}'),'map factor callback ack')
                    if arm=='clean' and not tested:
                        tested=True;vmap=rec['measurement'];good=odom(t,'prior_map','imu',vmap['position_m'],vmap['orientation_xyzw'],covariance(config['policy']))
                        bad=copy.deepcopy(good);bad.header.frame_id='enu';inject.publish(bad);wait(lambda:got(f'reject,{t},frame'),'frame negative')
                        bad=copy.deepcopy(good);bad.pose.covariance[0]=999.;inject.publish(bad);wait(lambda:got(f'reject,{t},covariance'),'cov negative')
                        bad=copy.deepcopy(good);set_time(bad.header.stamp,n+1000000000);inject.publish(bad);wait(lambda:got(f'reject,{n+1000000000},future'),'future negative')
                        bad=copy.deepcopy(good);set_time(bad.header.stamp,n-1000000000);inject.publish(bad);wait(lambda:got(f'reject,{n-1000000000},stale'),'stale negative')
                        inject.publish(good);wait(lambda:got(f'reject,{t},duplicate'),'duplicate negative')
                        bad=copy.deepcopy(good);set_time(bad.header.stamp,t+1);inject.publish(bad);wait(lambda:got(f'reject,{t+1},no_history'),'no exact LIO history negative')
                deliveries.append(dict(source_ns=str(t),measured_receipt_ns=x['measured_receipt_ns'],delivery_ns=str(n),latest_lio_ns=str(bridge.state_stamp),reason=why))
        elapsed=time.monotonic()-start
        require(li==len(local) and ei==len(events) and booted and registered,'source delivery incomplete')
        if arm=='clean':
            require(unpaired_n is not None,'negative unpaired source not exercised')
            wait(lambda:got(f'reject,{unpaired_n},unpaired'),'unpaired expiry negative')
        fp.publish(String(data='finish'));wait(lambda:got('finished'),'finish ack',10)
        require(proc.wait(timeout=10)==0,'native consumer failed')
        for kind in output:
            vals={int(row['stamp_ns']):[float(row[k]) for k in ('x','y','z','qx','qy','qz','qw')] for row in csv.DictReader((out/(kind+'.csv')).open())}
            wait(lambda:len(output[kind])==len(vals),'DDS output count')
            require(output[kind].keys()==vals.keys() and all(output[kind][n]==v for n,v in vals.items()),'DDS output differs from native state')
        require(all(v==1 for v in acks.values()),'duplicate acknowledgements')
        require(dict(statuses)==s['arms'][arm]['statuses'],'status counts')
        require(sorted(rejects)==sorted(req['expected_negative_rejections'] if arm=='clean' else []),'negative rejection')
        graph_topics=driver.get_topic_names_and_types()
        require(not any('NavSatFix' in t or 'gnss' in k.lower() or 'rtk' in k.lower() for k,ts in graph_topics for t in ts),'GNSS topic leak')
        write(out/'delivery.json',deliveries)
        result=dict(arm=arm,imu_acked=len(imus),lio_acked=len(local),statuses=dict(statuses),negative_rejections=rejects,output_roundtrip_exact=True,propagated=len(output['propagated']),optimized=len(output['optimized']),global_samples=len(output['map_world']),history_used=sum(x['reason']=='diagnostic_pose' and x['source_ns']!=x['latest_lio_ns'] for x in deliveries),wall_replay_s=elapsed,max_wall_lateness_s=max_late,measured_receipt_replay=True,simultaneous_live_matcher=False,promotion=False)
        write(out/'transport.json',result);print(json.dumps(result),flush=True)
    finally:
        if proc.poll() is None:proc.terminate();proc.wait(timeout=10)
        log.close()
        ex.remove_node(bridge);ex.remove_node(driver);bridge.destroy_node();driver.destroy_node();ex.shutdown()
def main():
    p=argparse.ArgumentParser();p.add_argument('--fixture',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--exe',type=Path,required=True);p.add_argument('--arm',required=True);a=p.parse_args()
    rclpy.init()
    try:run(a.arm,a.fixture,a.out/a.arm,a.exe)
    finally:rclpy.shutdown()
if __name__=='__main__':main()
