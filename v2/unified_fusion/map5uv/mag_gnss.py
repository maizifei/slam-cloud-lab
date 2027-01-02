"""MAG4D actual standalone GNSS stress trial on the exact S-H sensor tape.
Do not relabel sensor fix quality or force heading/ENU initialization."""
import sqlite3,sys
from collections import Counter
from pathlib import Path
import numpy as np,yaml
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map5st'))
import map_replay as old
sys.path.insert(0,str(H))
import audit_pair as audit
p=old.p;I,L,G=old.I,old.L,old.G
def prepare(scene,native,base,out):
    import rosbag2_py as rb
    from sensor_msgs.msg import NavSatFix
    from rclpy.serialization import deserialize_message
    audit.lock('map5S-MAG4D-'+scene+'-H-HF-map-diagnostic',base)
    raw,cfg,core,info=old.mag_raw(scene,native,base);q=p.read(base/'arm/input.json')
    assert p.fingerprint(raw)==q
    a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    a.update(enable_gnss=True,enable_map=False,map_fixture_only=False,map_recorded_prior_only=False,gnss_rate_hz=1.,gnss_gate_profile='recorded_2hz',gnss_quality_mode='off',gnss_covariance_policy='causal_report_history',joint_map_enu_mode='off',output_dir='REPLAY_OUTPUT_DIR')
    db=native/'native/measurements.sqlite3';gn=[];statuses=Counter();sigma=[];valid=[];fix=[]
    with sqlite3.connect(db.resolve().as_uri()+'?mode=ro&immutable=1',uri=True) as c:
        for r,t,b in c.execute("SELECT record_ns,header_ns,cdr FROM measurements WHERE topic='/ublox_gps_node/fix' ORDER BY record_ns,id"):
            msg=deserialize_message(b,NavSatFix);assert p.epoch(b)==t and msg.header.frame_id=='gps'
            statuses[int(msg.status.status)]+=1;gn.append((G,r,b))
            fix.append(dict(stamp_ns=t,record_ns=r,status=int(msg.status.status),covariance=list(msg.position_covariance),covariance_type=int(msg.position_covariance_type)))
            if msg.status.status>=0 and np.isfinite([msg.latitude,msg.longitude,msg.altitude]).all() and abs(msg.latitude)>1:
                sigma.append(float(np.sqrt(msg.position_covariance[0])));valid.append(t)
    assert len(valid)==(1203 if scene=='campus' else 224)
    out.mkdir(parents=True);data=sorted(raw+gn,key=lambda x:(x[1],(I,L,G).index(x[0])))
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(out/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n,typ in ((I,'sensor_msgs/msg/Imu'),(L,'nav_msgs/msg/Odometry'),(G,'sensor_msgs/msg/NavSatFix')):
        w.create_topic(rb.TopicMetadata(id=0,name=n,type=typ,serialization_format='cdr'))
    for n,t,b in data:w.write(n,b,t)
    del w
    assert list(p.rows(out/'bag'))==data
    new=p.fingerprint(data);assert all(new[k]==q[k] for k in q) and new[G]==p.fingerprint(gn)[G]
    (out/'adapter.yaml').write_text(yaml.safe_dump(cfg));(out/'core.yaml').write_text(yaml.safe_dump(core))
    (out/'qos.yaml').write_text(yaml.safe_dump({n:dict(history='keep_last',depth=512 if n==I else 100,reliability='reliable',durability='volatile') for n in new}))
    p.write(out/'input.json',new);p.write(out/'source.json',dict(arm='G-native',map_rows=[],source_bootstrap=None))
    p.write(out/'source-plan.json',dict(**info,GNSS_topic_alias_only=True,all_original_fix_CDR_preserved=True,source_status_counts=dict(statuses),valid_count=len(valid),initial_no_valid_duration_s=(valid[0]-q[I]['header_ns'][0])/1e9,valid_fix_last_ns=valid[-1],valid_sigma_horizontal_percentiles_m=np.percentile(sigma,[0,50,95,100]).tolist(),native_1Hz_fix=True,recorded_2hz_profile_is_available_candidate_not_1Hz_certified=True,GNSS_lever_arm_unverified_zero_hypothesis=True,standalone_not_RTK=True,formal_accuracy=False,promotion=False))
    p.write(out/'gnss-source-roster.json',fix)
def check(scene,out,base):
    q=p.read(out/'input.json');assert p.fingerprint(p.rows(out/'bag'))==q
    rep,tr,lio,_=audit.audit(out,scene,False,allow_gnss=True)
    h=p.read(base/'arm/input.json');assert all(q[k]==h[k] for k in (I,L))
    htr=audit.track(base/'arm/run/hf_local.tum');s=p.read(out/'run/adapter_summary.json')
    ix,jx=np.intersect1d(tr[:,0],htr[:,0],return_indices=True)[1:];assert len(ix)>0
    result=dict(stage='completed',scene=scene,diagnostic_only=True,source_plan=p.read(out/'source-plan.json'),group=rep,actual_GNSS_summary={k:v for k,v in s.items() if k.startswith('gnss_')},common_H_G_epochs=len(ix),H_G_displacement=audit.metric(tr[ix,1:4]-htr[jx,1:4]),H_G_displacement_not_accuracy=True,formal_accuracy=False,promotion=False)
    p.write(out/'report.json',result);print(result,flush=True)
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='prepare':prepare(a[0],*map(Path,a[1:]))
    elif mode=='replay':old.replay(Path(a[0]))
    else:check(a[0],*map(Path,a[1:]))
