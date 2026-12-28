from copy import deepcopy
from paused_gate import topology,HF,MONITOR,PLAYER
def endpoint(name,t,reliability='RELIABLE'):
    return dict(name=name.strip('/'),namespace='/',reliability=reliability,type=t,gid=[1])
def topic(p,s):
    return dict(publishers=p,subscriptions=s)
def tests():
    imu,lidar,gnss='/imu','/lidar','/gnss'
    lio='/super_lio_node'
    def sensor(t,subs):
        return topic([endpoint(PLAYER,t)],[endpoint(n,t,'BEST_EFFORT') for n in subs])
    g={imu:sensor('Imu',[HF,lio,MONITOR]),lidar:sensor('Cloud',[lio]),
       gnss:sensor('Fix',[HF,MONITOR]),
       '/lio/odom':topic([endpoint(lio,'Odom')],[endpoint(HF,'Odom'),endpoint(MONITOR,'Odom')]),
       '/clock':topic([endpoint(PLAYER,'Clock','BEST_EFFORT')],[endpoint(HF,'Clock'),endpoint(lio,'Clock')])}
    assert topology(g,imu,lidar,gnss)
    for t,kind in [(imu,'subscriptions'),(gnss,'subscriptions'),(lidar,'publishers'),
                   ('/lio/odom','publishers'),('/lio/odom','subscriptions'),('/clock','subscriptions')]:
        bad=deepcopy(g);bad[t][kind].pop()
        assert not topology(bad,imu,lidar,gnss),(t,kind)
    bad=deepcopy(g);bad[imu]['publishers'][0]['reliability']='BEST_EFFORT'
    assert not topology(bad,imu,lidar,gnss)
    bad=deepcopy(g);bad[gnss]['subscriptions'][0]['name']='wrong_node'
    assert not topology(bad,imu,lidar,gnss)
    print('paused topology: valid graph and eight negative cases PASS')
if __name__=='__main__':tests()
