"""Startup-only actual ROS graph tests; no sensor replay or equivalence claim."""
import json,os,signal,subprocess,sys,time
from pathlib import Path
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
node_name='rtk_hf_estimator'
def main():
    root=Path('evidence/map1a-endpoints').resolve();root.mkdir(parents=True,exist_ok=True)
    sources=[('native',Path('inputs/construction_seq1/native/hf_core.yaml'),Path('inputs/construction_seq1/native/C00/adapter_params.yaml')),
             ('legacy',Path('inputs/parking00/evidence/i2nav-b2/hf_core.yaml'),Path('inputs/parking00/evidence/i2nav-b2/adapter_params.yaml'))]
    exe=Path('v2_unified_overlay/install/rtk_hf_adapter/lib/rtk_hf_adapter/rtk_hf_estimator').resolve()
    rclpy.init();node=rclpy.create_node('map1a_graph_probe');out=[]
    def endpoints():
        match=lambda x:x.node_name==node_name
        return dict(lio=any(map(match,node.get_subscriptions_info_by_topic('/lio/odom'))),gnss=any(map(match,node.get_subscriptions_info_by_topic('/rtk/fixed'))),enu=any(map(match,node.get_publishers_info_by_topic('/rtk/fused_enu'))))
    try:
        for kind,core,adapter in sources:
            for mode in ('default','gnss_disabled','map_requested'):
                d=root/(kind+'-'+mode);d.mkdir()
                cmd=[str(exe),'--ros-args','--params-file',str(core.resolve()),'--params-file',str(adapter.resolve()),'-p','adapter.output_dir:='+str(d)]
                if mode=='gnss_disabled':cmd+=['-p','adapter.enable_gnss:=false']
                if mode=='map_requested':cmd+=['-p','adapter.enable_map:=true']
                with (d/'node.log').open('w') as f:
                    p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT)
                    try:
                        if mode=='map_requested':
                            assert p.wait(25)==1
                            assert 'live map source not implemented' in (d/'node.log').read_text()
                            out.append(dict(profile=kind,mode=mode,rejected=True));continue
                        deadline=time.monotonic()+35;stable=None
                        expected=dict(lio=True,gnss=mode=='default',enu=mode=='default')
                        while time.monotonic()<deadline:
                            assert p.poll() is None,(kind,mode,p.returncode)
                            rclpy.spin_once(node,timeout_sec=.2)
                            if endpoints()==expected:
                                stable=stable or time.monotonic()
                                if time.monotonic()-stable>=2:break
                            else:stable=None
                        else:raise AssertionError((kind,mode,endpoints(),expected))
                        client=node.create_client(SetParameters,'/rtk_hf_estimator/set_parameters')
                        assert client.wait_for_service(timeout_sec=10)
                        req=SetParameters.Request();req.parameters=[Parameter('adapter.enable_gnss',value=mode!='default').to_parameter_msg()]
                        future=client.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=10)
                        assert future.done() and not future.result().results[0].successful
                        node.destroy_client(client)
                        out.append(dict(profile=kind,mode=mode,endpoints=expected,read_only=True))
                    finally:
                        if p.poll() is None:
                            p.send_signal(signal.SIGINT)
                            try:p.wait(15)
                            except subprocess.TimeoutExpired:p.kill();p.wait();raise
                assert p.returncode==0
                s=json.loads((d/'adapter_summary.json').read_text())
                assert all(s[k]==0 for k in ('lio_received','gnss_seen','gnss_submitted','global_samples'))
                # Wait for previous graph endpoints to disappear before another node uses same name.
                end=time.monotonic()+20
                while any(endpoints().values()) and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.2)
                assert not any(endpoints().values())
        assert len(out)==6
        (root/'summary.json').write_text(json.dumps(dict(passed=True,checks=out,full_replay_equivalence=False,live_map=False,promotion=False),indent=2)+'\n')
    finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
