"""Same historical FPV2 actual IMU/LIO CDR and GNSS CDR, two frozen candidate
HF controls. Only topic alias and common terminal LIO exclusion; no map,
synthetic IMU, reference truth or fitted map-to-ENU pose."""
import collections,shutil,sys
from pathlib import Path
import numpy as np,yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4c'));import hf_control as hc
p=hc.p;f=hc.native()
I,L,G=p.IMU,p.LIO,p.GNSS
RAW='/os_cloud_node/imu/data_raw'
def prep(mode,src,out):
    import rosbag2_py as rb
    assert mode in ('H','G-native')
    out.mkdir(parents=True,exist_ok=True)
    lock=p.read(U/'map5h/LIO_LOCK.json');hc.receipt.meta(lock);hc.receipt.tree(lock,src)
    original=list(p.rows(src/'f2a2-bag'));raw=p.fingerprint(original)
    assert {n:z['count'] for n,z in raw.items()}=={RAW:49198,L:4911,G:209}
    end=raw[RAW]['header_ns'][-1]
    shared=[(I if n==RAW else n,r,b) for n,r,b in original if n==RAW or (n==L and p.epoch(b)+80_000_000<=end)]
    gnss=[(n,r,b) for n,r,b in original if n==G]
    q0=p.fingerprint(shared);qg=p.fingerprint(gnss)
    assert q0[I]==raw[RAW] and qg[G]==raw[G]
    data=sorted(shared+(gnss if mode=='G-native' else []),key=lambda x:x[1])
    writer=rb.SequentialWriter();writer.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    types={I:'sensor_msgs/msg/Imu',L:'nav_msgs/msg/Odometry',G:'sensor_msgs/msg/NavSatFix'}
    q=p.fingerprint(data)
    for n in q:writer.create_topic(rb.TopicMetadata(id=0,name=n,type=types[n],serialization_format='cdr'))
    for n,t,b in data:writer.write(n,b,t)
    del writer
    assert list(p.rows(out/'bag'))==data and all(q[n]==q0[n] for n in (I,L))
    a=src/'f2a2/C1';cfg=yaml.safe_load((a/'params.yaml').read_text());prm=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    # Historical source rates and parameters; specify current candidate's
    # recorded_2hz gate and baseline causal covariance policy explicitly.
    assert prm['gnss_rate_hz']==2.0 and prm['factor_delay_s']==.08
    prm.update(enable_gnss=mode=='G-native',enable_map=False,map_fixture_only=False,map_recorded_prior_only=False,joint_map_enu_mode='off',gnss_gate_profile='recorded_2hz',gnss_quality_mode='off',alignment_policy='baseline',gnss_covariance_policy='causal_report_history',c1_diagnostics=True,output_dir='REPLAY_OUTPUT_DIR')
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(src/'f2a2/core.yaml',out/'core.yaml')
    (out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in q}))
    p.write(out/'input.json',q);p.write(out/'source.json',dict(arm=mode,map_rows=[],source_bootstrap=None))
    p.write(out/'source-plan.json',dict(arm=mode,raw_counts={k:v['count'] for k,v in raw.items()},input_counts={k:v['count'] for k,v in q.items()},shared_fingerprints=p.compact(q0),GNSS_fingerprint=p.compact(qg),raw_IMU_CDR_exact=True,IMU_topic_alias_only=True,common_terminal_lio_excluded=raw[L]['count']-q0[L]['count'],original_no_lio_receive_timing=True,GNSS_lever_arm_zero_historical_candidate=True,GNSS_covariance_not_independently_calibrated=True,formal_accuracy=False,promotion=False))
def audit(out):
    d=out/'run';q=p.read(out/'input.json');mode=p.read(out/'source.json')['arm'];s=p.read(d/'adapter_summary.json')
    imu=f.s.nsrows(d/'imu_received_ns.txt');lio=f.traj(d/'lio_local.tum');tr=f.traj(d/'hf_local.tum')
    assert imu==q[I]['header_ns'] and len(lio)==q[L]['count']==s['lio_received'];assert p.fingerprint(p.rows(out/'bag'))==q
    assert np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
    buf,mx=f.factor_audit(d,s);assert len(buf['MapAbsolute'])==0 and len(buf['LioAbsolute'])>0 and not (d/'map_prior_received_ns.txt').exists()
    if mode=='H':assert not s['heading_locked'] and not (d/'gnss_received_ns.txt').exists() and len(buf['GNSS_fixed'])==0
    else:
        assert f.s.nsrows(d/'gnss_received_ns.txt')==q[G]['header_ns']
    a=dict(stage='completed',mode=mode,actual_factor_counts={k:len(buf[k]) for k in ('LioAbsolute','GNSS_fixed','MapAbsolute')},association_max_s=mx,heading_locked=s['heading_locked'],map_disabled=True,IMU_receipt_exact=True,LIO_receipt_exact=True,GNSS_receipt_exact=G in q,output_samples=len(tr),max_gap_s=float(np.max(np.diff(tr[:,0]))),max_step_m=float(np.max(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1))),candidate_runtime_gate=mode=='H' or (s['heading_locked'] and len(buf['GNSS_fixed'])>0),formal_accuracy=False,promotion=False,source_plan=p.read(out/'source-plan.json'))
    p.write(out/'report.json',a);print(a,flush=True)
    assert a['candidate_runtime_gate']
if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='prepare':prep(args[0],*map(Path,args[1:]))
    elif mode=='replay':hc.replay(Path(args[0]))
    elif mode=='audit':audit(Path(args[0]))
