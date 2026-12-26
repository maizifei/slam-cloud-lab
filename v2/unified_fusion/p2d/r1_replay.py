#!/usr/bin/env python3
"""D1-R1 only changes transport startup. Reuse the D1 runtime and all D1 audit gates."""
import collections
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml
import fpv2_replay as d1


def start_gate(node, processes, out, trace):
    import rclpy
    from rclpy.qos import ReliabilityPolicy
    from rosbag2_interfaces.srv import IsPaused, Resume

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
        assert future.done() and future.result() is not None, 'player service timeout'
        return future.result()

    def endpoints(topic):
        def row(e):
            return dict(name=e.node_name, namespace=e.node_namespace,
                        reliability=e.qos_profile.reliability.name,
                        gid=list(e.endpoint_gid), type=e.topic_type)
        p = node.get_publishers_info_by_topic(topic)
        s = node.get_subscriptions_info_by_topic(topic)
        ok = (len(p) == len(s) == 1 and p[0].node_name == 'rosbag2_player'
              and s[0].node_name == 'rtk_hf_estimator'
              and p[0].topic_type == s[0].topic_type
              and all(e.qos_profile.reliability == ReliabilityPolicy.RELIABLE for e in p+s))
        return ok, dict(publishers=[row(e) for e in p], subscriptions=[row(e) for e in s])

    paused = node.create_client(IsPaused, '/rosbag2_player/is_paused')
    resume = node.create_client(Resume, '/rosbag2_player/resume')
    start = time.monotonic()
    stable = None
    prior = None
    receipt = dict(ready=False, resumed=False, pre_resume_trace_empty=False)
    try:
        while time.monotonic()-start < 75.:
            assert all(p.poll() is None for p in processes), 'replay process exited before resume'
            rclpy.spin_once(node, timeout_sec=.15)
            snapshots = {k:endpoints(k) for k in d1.TOPICS}
            rows = {k:r for k,(_,r) in snapshots.items()}
            receipt['endpoints'] = rows
            if all(ok for ok,_ in snapshots.values()) and paused.service_is_ready() and resume.service_is_ready():
                if rows != prior:
                    stable = time.monotonic()
                    prior = rows
                if time.monotonic()-stable >= 4.:
                    break
            else:
                stable = None
                prior = None
        else:
            raise RuntimeError('reliable graph not stable within 75 seconds')
        assert call(paused, IsPaused.Request()).paused, 'player not paused'
        receipt['ready'] = True
        receipt['stable_seconds'] = time.monotonic()-stable
        receipt['wait_seconds'] = time.monotonic()-start
        # This is a negative check only. The exact callback tape after exit is authoritative.
        receipt['pre_resume_trace_empty'] = all(not f.exists() or not f.stat().st_size for f in trace)
        assert receipt['pre_resume_trace_empty'], 'callbacks before resume'
        call(resume, Resume.Request())
        assert not call(paused, IsPaused.Request()).paused, 'player did not resume'
        receipt['resumed'] = True
    finally:
        d1.write(out, receipt)
        print(json.dumps(receipt,indent=2),flush=True)


def replay(src,out):
    import rclpy
    from rclpy.node import Node
    out.mkdir(exist_ok=True)
    d=out/'C00';d.mkdir(exist_ok=True)
    q,_=d1.tape(src/'bag')
    assert q==json.loads((src/'input.json').read_text())
    env=dict(os.environ,HF_E2CR2_IMU_TRACE=str(d/'imu_received_ns.txt'),HF_E2CR2R2_TRACE_DIR=str(d))
    exe=Path(subprocess.check_output(['ros2','pkg','prefix','rtk_hf_adapter'],text=True).strip())/'lib/rtk_hf_adapter/rtk_hf_estimator'
    assert exe.is_file()
    rclpy.init();node=Node('p2d_r1_start_gate');hf=player=None;receipt={}
    with (d/'hf.log').open('w') as hf_log,(d/'player.log').open('w') as player_log:
        try:
            hf=subprocess.Popen([str(exe),'--ros-args','--params-file',str(src/'core.yaml'),
                '--params-file',str(src/'adapter.yaml'),'-r','/imu_topic:='+d1.IMU],
                env=env,stdout=hf_log,stderr=subprocess.STDOUT,start_new_session=True)
            player=subprocess.Popen(['ros2','bag','play',str(src/'bag'),'--rate','1',
                '--start-paused','--disable-keyboard-controls','--wait-for-all-acked','5000',
                '--qos-profile-overrides-path',str(src/'qos.yaml'),'--topics',*d1.TOPICS],
                stdout=player_log,stderr=subprocess.STDOUT,start_new_session=True)
            start_gate(node,(hf,player),out/'startup_gate.json',
                       [d/'imu_received_ns.txt',d/'gnss_received_ns.txt',d/'lio_local.tum'])
            started=time.monotonic()
            while player.poll() is None:
                assert hf.poll() is None,'estimator exited during replay'
                assert time.monotonic()-started<650,'replay timeout'
                time.sleep(.15)
            receipt.update(player_exit=player.returncode,wall_s=time.monotonic()-started,estimator_alive=hf.poll() is None)
            assert player.returncode==0 and receipt['estimator_alive']
            time.sleep(6)   # drain DDS callbacks, never synthesize later sensor epochs
        finally:
            d1.stop(player)
            receipt['estimator_exit']=d1.stop(hf)
            node.destroy_node();rclpy.shutdown();d1.write(out/'execution.json',receipt)
    assert receipt['estimator_exit']==0,receipt
    assert d1.tape(src/'bag')[0]==q
    d1.write(out/'input-after.json',q)


def audit(src,out,arm):
    # D1 writes its complete report before raising on any failed gate. Keep
    # that report and add R1 evidence even when strict association fails.
    try:
        d1.audit(src,out,arm)
    except AssertionError:
        if not (out/'report.json').is_file():
            raise
    report=json.loads((out/'report.json').read_text())
    _,expected=d1.tape(src/'bag')
    d=out/'C00'
    actual=[int(x) for x in (d/'imu_received_ns.txt').read_text().splitlines()]
    missing=collections.Counter(expected[d1.IMU])-collections.Counter(actual)
    extra=collections.Counter(actual)-collections.Counter(expected[d1.IMU])
    gate=json.loads((out/'startup_gate.json').read_text())
    core=yaml.safe_load((src/'core.yaml').read_text())
    def find(obj,key):
        if isinstance(obj,dict):
            if key in obj:return obj[key]
            for v in obj.values():
                x=find(v,key)
                if x is not None:return x
        return None
    stride=find(core,'createStateEveryNthImuMeasurement')
    rate=find(core,'imuRate')
    delay=report['policy']['factor_delay_s']
    # Explicitly account for the intentionally unsupported final delayed LIO
    # suffix. It cannot acquire a newer real state after the recorded IMU ends.
    last_imu=expected[d1.IMU][-1]
    tail=[x for x in expected[d1.LIO] if x+round(delay*1e9)>last_imu]
    pending=report['summary']['lio_pending_at_shutdown']
    checks=report['checks']
    checks.update(stable_paused_start=gate['ready'] and gate['resumed'] and gate['stable_seconds']>=4. and gate['pre_resume_trace_empty'],
                  frozen_grid=(rate,stride,delay)==(100.,4,.08),
                  lio_tail_explicit=pending==len(tail) and report['summary']['gnss_pending_at_shutdown']==0)
    report.update(stage='P2-D1-R1',transport_only=True,
                  imu_missing_ns=list(missing.elements()),imu_extra_ns=list(extra.elements()),
                  startup_gate=gate,grid=dict(imu_rate=rate,stride=stride),
                  tail=dict(last_imu_ns=last_imu,delayed_lio_epochs_beyond_imu_end=tail,pending_count=pending,synthetic_tail=False),
                  passed=all(checks.values()))
    d1.write(out/'r1-report.json',report)
    print(json.dumps(report,indent=2),flush=True)
    assert report['passed'],checks


if __name__=='__main__':
    action=sys.argv[1];src,out=map(Path,sys.argv[2:4])
    if action=='prepare':d1.prepare(src,out,sys.argv[4])
    elif action=='replay':replay(src,out)
    elif action=='audit':audit(src,out,sys.argv[4])
    else:raise ValueError(action)
