"""Map-4W-R1: same historical CDR, deterministic map messages.
Sparse and dense builders are independent; dense retains exact historical anchor.
All measured IMU/LIO/GNSS CDR including delivery timestamps are copied unchanged.
"""
import sys,shutil
from pathlib import Path
import numpy as np,yaml
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4w'))
import joint_tapes as jt
from joint_tapes import p,read,write,sha,I,L,G,A,M,hg
from dense_prepare import select as dense_select
import canonical_cdr as cdr
def bundle(mode,tapes,batch,shadow,previous,feedback=None):
    assert mode in ('sparse','dense');c=jt.contract()
    z=jt.plan(tapes,batch,shadow,previous)
    old=read(previous/'arm/input.json')
    historic=cdr.load_historical(previous/'arm/map-plan.json',old);assert p.fingerprint(historic)=={k:old[k] for k in (A,M)}
    if mode=='dense':
        assert feedback is not None;z=dense_select(previous/'arm',feedback)
        amap=[r for r in historic if r[0]==A]+cdr.dense_rows(z)
    else:amap=historic
    assert p.fingerprint(amap)[A]==old[A] and len(amap)==z['clean_map_count']+1
    if mode=='sparse':assert p.fingerprint(amap)[M]==old[M]
    qg=read(tapes/'G-native/input.json');qh=read(tapes/'H/input.json')
    g=list(p.rows(tapes/'G-native/bag'));h=list(p.rows(tapes/'H/bag'))
    assert p.fingerprint(g)==qg and p.fingerprint(h)==qh and [r for r in g if r[0] in (I,L)]==h
    assert p.compact(qg)=={k:c['shared_fingerprints'][k] for k in (I,L,G)} and p.compact(qh)=={k:c['shared_fingerprints'][k] for k in (I,L)}
    grow=[r for r in g if r[0]==G];data={}
    for arm in (('M050','G-anchor','J050') if mode=='sparse' else ('M050','J050')):
        topics=(I,L,A,M) if arm=='M050' else (I,L,G,A) if arm=='G-anchor' else (I,L,G,A,M)
        rows=sorted([r for r in h+grow+amap if r[0] in topics],key=lambda r:(r[1],topics.index(r[0])))
        q=p.fingerprint(rows)
        assert all(p.compact(q)[k]==c['shared_fingerprints'][k] for k in q if not (mode=='dense' and k==M))
        if mode=='sparse' and arm=='M050':assert q==old
        data[arm]=(topics,rows,q)
    return z,amap,grow,data
def report(mode,z,data):
    c=jt.contract();bags={k:p.compact(v[2]) for k,v in data.items()}
    for k in (I,L,A,M):assert bags['M050'][k]==bags['J050'][k]
    if mode=='sparse':
        for k in (I,L,G,A):assert bags['G-anchor'][k]==bags['J050'][k]
    r=dict(stage='Map-4W-R1-exact-canonical-'+mode,contract_sha256=sha(H.parent/'map4w/CONTRACT.json'),bags=bags,clean_map_count=z['clean_map_count'],inside_longest_fixed_gap=z.get('map_observations_inside_largest_fixed_gap',0),historical_anchor_CDR_exact=True,exact_previous_M_reconstruction=mode=='sparse',exact_shared_CDR=True,formal_accuracy=False,promotion=False)
    return r
def write_exact_bag(rb,path,topics,rows):
    """Internal row contract (topic, delivery_ns, CDR); Jazzy writer takes (topic, CDR, delivery_ns)."""
    w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(path),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for n in topics:
        w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'sensor_msgs/msg/NavSatFix' if n==G else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for n,t,b in rows:
        assert isinstance(n,str) and isinstance(t,int) and isinstance(b,bytes), (n,type(t),type(b))
        w.write(n,b,t)
    del w
    actual=list(p.rows(path))
    assert actual==rows and p.fingerprint(actual)==p.fingerprint(rows), 'ROS2 actual read-back differs from canonical rows'
    return actual

def writer_smoke(rb,data,out):
    """Exercise actual Jazzy bindings and SQLite readback on one real CDR row per topic per arm."""
    import tempfile
    results={}
    with tempfile.TemporaryDirectory(prefix='map4wr2-writer-') as tmp:
        for arm,(topics,rows,q) in data.items():
            seen=set();sample=[]
            for r in rows:
                if r[0] not in seen:
                    sample.append(r);seen.add(r[0])
                if seen==set(topics):break
            assert seen==set(topics)
            actual=write_exact_bag(rb,Path(tmp)/arm,topics,sample)
            results[arm]=p.compact(p.fingerprint(actual))
    write(out,dict(stage='Map-4W-R2-real-Jazzy-writer-smoke',api='write(topic,cdr_bytes,delivery_ns)',all_arms_real_first_topic_rows_exact=True,arms=results))
def prepare(mode,tapes,batch,shadow,previous,out,feedback=None):
    import rosbag2_py as rb
    from sensor_msgs.msg import NavSatFix
    from rclpy.serialization import deserialize_message
    c=jt.contract();z,amap,grow,data=bundle(mode,tapes,batch,shadow,previous,feedback);out.mkdir(parents=True,exist_ok=False)
    cdr.verify_ros(amap,z,out/'map-cdr-semantic-and-native-comparator.json')
    # Keep these receipts outside the bag tree so failure uploads retain them.
    shutil.copyfile(out/'map-cdr-semantic-and-native-comparator.json',out.parent/'map-cdr-semantic-and-native-comparator.json')
    writer_smoke(rb,data,out/'writer-smoke.json')
    shutil.copyfile(out/'writer-smoke.json',out.parent/'writer-smoke.json')
    gnss=[]
    for n,d,b in grow:
        m=deserialize_message(b,NavSatFix);t=p.epoch(b);assert m.header.frame_id=='gnss_antenna' and m.status.status==0 and m.position_covariance_type==2
        assert np.array_equal(np.array(m.position_covariance).reshape(3,3),np.diag(c['gnss_input_covariance_m2']))
        gnss.append(dict(source_ns=t,delivery_ns=d,lat_lon_h=[m.latitude,m.longitude,m.altitude]))
    prior=previous/'arm';assert sha(prior/'core.yaml')==sha(tapes/'H/core.yaml')==sha(tapes/'G-native/core.yaml')==read(tapes/'prepare-report.json')['core_sha256']
    for arm,(topics,rows,q) in data.items():
        d=out/arm;d.mkdir();cfg=yaml.safe_load((prior/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        assert not a['enable_gnss'] and a['enable_map'] and a['map_anchor_mode']=='dataset_diagnostic' and a['joint_map_enu_mode']=='off' and a['map_anchor_asset_sha256']==c['source_map_sha256']
        a['output_dir']='REPLAY_OUTPUT_DIR'
        if arm!='M050':
            a.update(enable_gnss=True,enable_map=arm=='J050',map_recorded_prior_only=arm=='J050',map_anchor_mode='dataset_joint_diagnostic',joint_map_enu_mode='dataset_joint' if arm=='J050' else 'dataset_anchor_only',joint_georef_sha256=sha(H.parent/'map4w/CONTRACT.json'),joint_gnss_tape_sha256=c['gnss_cdr_sha256'])
            assert a['gnss_quality_mode']=='off'
        actual=write_exact_bag(rb,d/'bag',topics,rows);assert p.fingerprint(actual)==q
        write(d/'input.json',q);write(d/'map-plan.json',z);write(d/'common-input.json',p.compact({k:q[k] for k in (I,L)}))
        write(d/'source.json',dict(arm=arm,source_bootstrap=z['source_bootstrap'],map_rows=z['map_rows'] if M in topics else [],gnss_rows=gnss if G in topics else []))
        for k in ('plan.json','lio-roster.json','core.yaml'):shutil.copyfile(prior/k,d/k)
        if arm!='M050':shutil.copyfile(H.parent/'map4w/CONTRACT.json',d/'georef.json')
        (d/'adapter.yaml').write_text(yaml.safe_dump(cfg));(d/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==I else 100,reliability='reliable',durability='volatile') for k in topics}))
        if mode=='dense':
            write(d/'dense-source.json',dict(shadow_sha256=z['dense_feedback_shadow_sha256'],map_fingerprint=p.compact(q)[M],map_count=z['clean_map_count'],inside_longest_fixed_gap=z['map_observations_inside_largest_fixed_gap'],source_map_sha256=z['map_sha256'],exact_prior_anchor=True,formal_accuracy=False,promotion=False))
    r=report(mode,z,data);r['ROS_semantic_check']=sha(out/'map-cdr-semantic-and-native-comparator.json');r['ROS_writer_smoke']=sha(out/'writer-smoke.json');write(out/'prepare-report.json',r);print(r,flush=True)
if __name__=='__main__':
    mode,method,*args=sys.argv[1:];a=list(map(Path,args))
    if method=='plan':
        z,_,_,data=bundle(mode,*a);print(report(mode,z,data))
    elif method=='prepare':prepare(mode,*a)
    else:raise ValueError(method)
