"""Extend the recorded map stream only using qualified causal feedback shadow.
Preserve original M/J IMU/LIO/GNSS/anchor bytes and source map gauge.
"""
import sys,shutil
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent
from joint_tapes import p,read,write,sha,hg,contract,I,L,G,A,M
def select(mroot,shadow):
    c=contract();s=read(shadow/'report.json');z=read(mroot/'map-plan.json');q=read(mroot/'input.json')
    assert s['policy']=='feedback' and s['source_map_mode']=='gnss' and s['map_sha256']==c['source_map_sha256']==z['map_sha256']
    assert s['no_query_survey'] and s['no_future_data'] and s['summary']['inside_longest_fixed_gap']['split_pass']>0
    assert z['bootstrap_ns']==c['boot_ns'] and z['approval_ns']==c['approval_ns'] and z['source_bootstrap']['anchor_b1_report_sha256']==c['query_shadow_sha256']
    assert p.compact(q)=={k:c['shared_fingerprints'][k] for k in (I,L,A,M)}
    im=np.array(q[I]['header_ns'],np.int64);lio=set(q[L]['header_ns'])
    rows=[];accepted_past=set()
    for r in s['rows']:
        t=r['source_ns'];prev=r['seed_from_accepted_ns']
        assert prev is None or (prev<t and prev in accepted_past)
        if not r['independent_split_pass']:continue
        assert r['split']['passed'];accepted_past.add(t)
        if t<=z['approval_ns'] or t not in lio or t+250_000_000>im[-1]:continue
        d=int(im[np.searchsorted(im,t+200_000_000)]);assert 200_000_000<=d-t<=250_000_000
        T=np.array(r['T_map_imu']);assert T.shape==(4,4) and np.isfinite(T).all() and abs(np.linalg.det(T[:3,:3])-1)<1e-7
        rows.append(dict(source_ns=t,delivery_ns=d,T_map_imu=T.tolist(),record=dict(measurement=dict(position_m=T[:3,3].tolist(),orientation_xyzw=Rotation.from_matrix(T[:3,:3]).as_quat().tolist())),seed_from_accepted_ns=prev))
    a,b=s['largest_fixed_gap_ns'];n=sum(a<r['source_ns']<b for r in rows)
    assert len(rows)>z['clean_map_count'] and n>0
    z.update(clean_map_count=len(rows),map_rows=rows,dense_feedback_shadow_sha256=sha(shadow/'report.json'),map_observations_inside_largest_fixed_gap=n,largest_fixed_gap_ns=[a,b])
    return z
def prepare(sparse,shadow,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message,deserialize_message
    c=contract();z=select(sparse/'M050',shadow);prep=read(sparse/'prepare-report.json');assert prep['contract_sha256']==sha(H/'CONTRACT.json')
    out.mkdir(parents=True);cov=[0.]*36
    for j in range(6):cov[7*j]=.25 if j<3 else .04
    maps=[]
    for x in z['map_rows']:
        t=x['source_ns'];T=np.array(x['T_map_imu']);m=Odometry();hg.stamp(m,t);m.header.frame_id='prior_map';m.child_frame_id='imu'
        m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,T[:3,3])
        m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
        m.pose.covariance=cov;v=serialize_message(m);assert deserialize_message(v,Odometry)==m and p.epoch(v)==t
        maps.append((M,x['delivery_ns'],v))
    receipts={}
    for arm in ('M050','J050'):
        o=sparse/arm;d=out/arm;d.mkdir()
        q=read(o/'input.json');raw=list(p.rows(o/'bag'));assert p.fingerprint(raw)==q and p.compact(q)==prep['bags'][arm]
        topics=(I,L,G,A,M) if arm=='J050' else (I,L,A,M)
        data=sorted([v for v in raw if v[0]!=M]+maps,key=lambda v:(v[1],topics.index(v[0])))
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(d/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for n in topics:w.create_topic(rb.TopicMetadata(id=0,name=n,type='sensor_msgs/msg/Imu' if n==I else 'sensor_msgs/msg/NavSatFix' if n==G else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
        for n,t,v in data:w.write(n,v,t)
        del w
        assert list(p.rows(d/'bag'))==data;Q=p.fingerprint(data);assert all(Q[k]==q[k] for k in q if k!=M)
        receipts[arm]=p.compact(Q);write(d/'input.json',Q);write(d/'map-plan.json',z)
        src=read(o/'source.json');src['map_rows']=z['map_rows'];write(d/'source.json',src)
        for k in ('common-input.json','plan.json','lio-roster.json','core.yaml','qos.yaml','adapter.yaml','georef.json'):
            if (o/k).is_file():shutil.copyfile(o/k,d/k)
        write(d/'dense-source.json',dict(shadow_sha256=z['dense_feedback_shadow_sha256'],map_fingerprint=p.compact(Q)[M],map_count=z['clean_map_count'],inside_longest_fixed_gap=z['map_observations_inside_largest_fixed_gap'],source_map_sha256=z['map_sha256'],exact_prior_anchor=True,formal_accuracy=False,promotion=False))
    assert receipts['M050'][M]==receipts['J050'][M]
    write(out/'prepare-report.json',dict(stage='Map-4W-dense-recorded-feedback-tape',contract_sha256=sha(H/'CONTRACT.json'),bags=receipts,exact_shared_CDR=True,clean_map_count=z['clean_map_count'],inside_longest_fixed_gap=z['map_observations_inside_largest_fixed_gap'],formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*a=sys.argv[1:];a=list(map(Path,a))
    if mode=='plan':
        z=select(*a);print(z['clean_map_count'],z['map_observations_inside_largest_fixed_gap'])
    elif mode=='prepare':prepare(*a)
    else:raise ValueError(mode)
