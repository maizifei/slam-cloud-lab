"""Replay-only paused ROS graph startup barrier. No sensor rewriting or estimator changes."""
import json
import time

STABLE_SECONDS = 8.0
TIMEOUT_SECONDS = 90.0
SENSOR_FILES = ('imu_received_ns.txt','lio_imu_received_ns.txt',
                'lio_lidar_received_ns.txt','gnss_received_ns.txt')
HF = '/rtk_hf_estimator'
MONITOR = '/i2nav_hf_monitor'
PLAYER = '/rosbag2_player'

def _node(row):
    return row['namespace'].rstrip('/') + '/' + row['name']

def _ids(rows):
    return {_node(r) for r in rows}

def topology(snapshot, imu, lidar, gnss):
    """Exact sensor endpoints; HF, LIO and monitor must all be discovered."""
    lio_pub = snapshot['/lio/odom']['publishers']
    if len(lio_pub) != 1:
        return False
    lio = _node(lio_pub[0])
    if lio in (HF, MONITOR, PLAYER):
        return False
    requirements = {imu: {HF, lio, MONITOR}, lidar: {lio}, gnss: {HF, MONITOR}}
    for topic, receivers in requirements.items():
        p = snapshot[topic]['publishers']
        s = snapshot[topic]['subscriptions']
        if len(p) != 1 or _node(p[0]) != PLAYER or p[0]['reliability'] != 'RELIABLE':
            return False
        if len(s) != len(receivers) or _ids(s) != receivers:
            return False
        if any(r['type'] != p[0]['type'] or r['reliability'] not in ('RELIABLE', 'BEST_EFFORT') for r in s):
            return False
    odom_sub = snapshot['/lio/odom']['subscriptions']
    if not {HF, MONITOR} <= _ids(odom_sub):
        return False
    if any(r['type'] != lio_pub[0]['type'] for r in odom_sub):
        return False
    clock = snapshot['/clock']
    if len(clock['publishers']) != 1 or _node(clock['publishers'][0]) != PLAYER:
        return False
    if not {HF, lio} <= _ids(clock['subscriptions']):
        return False
    return True

def wait_and_resume(node, processes, player, out, counts, imu, lidar, gnss):
    import rclpy
    from rosbag2_interfaces.srv import IsPaused, Resume

    def rows(infos):
        return sorted((dict(name=e.node_name, namespace=e.node_namespace,
                            reliability=e.qos_profile.reliability.name,
                            gid=list(e.endpoint_gid), type=e.topic_type)
                       for e in infos), key=lambda r:(r['namespace'],r['name'],r['gid']))

    def read_graph():
        return {topic: dict(publishers=rows(node.get_publishers_info_by_topic(topic)),
                            subscriptions=rows(node.get_subscriptions_info_by_topic(topic)))
                for topic in (imu,lidar,gnss,'/lio/odom','/clock')}

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
        if not future.done() or future.result() is None:
            raise RuntimeError('rosbag2 player service timeout')
        return future.result()

    paused = node.create_client(IsPaused,'/rosbag2_player/is_paused')
    resume = node.create_client(Resume,'/rosbag2_player/resume')
    begin=time.monotonic(); stable=None; prior=None
    receipt=dict(ready=False, resumed=False, pre_resume_trace_empty=False,
                 initially_paused=False, stable_seconds=0., transport_only=True,
                 sensor_topics=[imu,lidar,gnss], promotion=False)
    try:
        while time.monotonic()-begin < TIMEOUT_SECONDS:
            if any(p.poll() is not None for p in [*processes,player]):
                raise RuntimeError('process exited before paused startup gate')
            rclpy.spin_once(node,timeout_sec=.1)
            snap=read_graph();receipt['endpoints']=snap
            if topology(snap,imu,lidar,gnss) and paused.service_is_ready() and resume.service_is_ready():
                if snap != prior:
                    stable=time.monotonic();prior=snap
                if time.monotonic()-stable >= STABLE_SECONDS:
                    break
            else:
                prior=None;stable=None
        else:
            raise RuntimeError('expected publisher/subscriber topology did not stabilize')
        receipt['stable_seconds']=time.monotonic()-stable
        receipt['initially_paused']=bool(call(paused,IsPaused.Request()).paused)
        if not receipt['initially_paused']:
            raise RuntimeError('player was not paused')
        # Recheck after service response; graph must not change, data must not arrive pre-resume.
        if read_graph()!=prior:
            raise RuntimeError('endpoint topology changed before resume')
        receipt['pre_resume_trace_empty']=all(not (out/f).exists() or (out/f).stat().st_size==0
                                             for f in SENSOR_FILES)
        receipt['pre_resume_monitor_counts']=dict(counts)
        if not receipt['pre_resume_trace_empty'] or any(counts.values()):
            raise RuntimeError('sensor or odometry callback before resume')
        receipt['ready']=True
        call(resume,Resume.Request())
        receipt['resumed']=not bool(call(paused,IsPaused.Request()).paused)
        if not receipt['resumed']:
            raise RuntimeError('player did not resume')
    finally:
        receipt['wait_seconds']=time.monotonic()-begin
        (out/'paused_start_gate.json').write_text(json.dumps(receipt,indent=2)+'\n')
        print('paused_start_gate.json',json.dumps(receipt),flush=True)
