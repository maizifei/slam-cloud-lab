"""Actual H/M replay on identical native sensor CDR; archived, reference-seeded
geometry is deliberately diagnostic, not a qualified localization observation.
"""
import bisect,collections,json,math,shutil,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4c'))
import hf_control as hc
sys.path.insert(0,str(U/'map4wr1'))
import canonical_cdr as cdr
p=hc.p
I,L,A,M,G=p.IMU,p.LIO,p.ANCHOR,p.MAP,p.GNSS
def r(path):return json.loads(path.read_text())
def write(path,value):path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
def qualify(roster,imu_ticks):
    # Actual real native IMU epochs AND original bag receipt epochs.
    # No fabricated IMU or physical-delay assertion.
    accepted=[x for x in roster if x['disposition']=='diagnostic_timing_candidate']
    ht=[x[0] for x in imu_ticks];bt=[x[1] for x in imu_ticks]
    assert all(a<b for a,b in zip(ht,ht[1:])) and all(a<=b for a,b in zip(bt,bt[1:]))
    checks=[];boot=None;approval=None
    for row in accepted:
        t=row['source_ns']
        old=[x for x in checks if x['release_proxy_ns']<t]
        if row['split_checked'] and len(old)>=3:
            ix=bisect.bisect_left(ht,t+300_000_000)
            if ix<len(ht):
                a,b=imu_ticks[ix]
                if 100_000_000<=a-t<=2_000_000_000 and b>=row['release_proxy_ns'] and b-t<=500_000_000:
                    boot=row;approval=(a,b);checks=old[:3];break
        if row['split_checked']:checks.append(row)
    assert boot and approval,'insufficient independent split witnesses for diagnostic anchor'
    dispositions=collections.Counter();rows=[]
    for x in accepted:
        t=x['source_ns']
        if t<=approval[0]:dispositions['reserved_pre_approval']=dispositions['reserved_pre_approval']+1;continue
        ix=bisect.bisect_left(bt,x['release_proxy_ns'])
        if ix==len(bt) or ht[ix]<t or bt[ix]-t>250_000_000 or ht[ix]-t>300_000_000 or bt[ix]<=approval[1]:
            dispositions['no_real_tick_or_timing_gate']+=1;continue
        rows.append((x,bt[ix]));dispositions['scheduled']+=1
    assert rows and all(x[0]['source_ns']<y[0]['source_ns'] and x[1]<y[1] for x,y in zip(rows,rows[1:]))
    return boot,approval,checks,rows,dict(dispositions)
def prepare(dataset,original,template,old,qual,matcher,out):
    import rosbag2_py as rb
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    hc.prepare(dataset,original,template,out/'H')
    base=out/'H';q=r(base/'input.json')
    assert q==r(old/'arm/input.json') and r(base/'source-plan.json')==r(old/'arm/source-plan.json') and hc.sha(base/'core.yaml')==hc.sha(old/'arm/core.yaml')
    result=r(qual/'qualification.json');report=r(matcher/'report.json')
    assert result['dataset']==dataset==report['dataset'] and result['reference_derived_seed'] and result['geometry_frame_not_certified'] and not result['formal_map_factor_admission']
    rr=r(qual/'candidate-roster.json');src=[json.loads(x) for x in (matcher/'matching.jsonl').read_text().splitlines()]
    src={x['stamp_ns']:x for x in src if x['status']=='accepted'}
    assert len(rr)==len(src)==result['archive_geometry_accepted']
    for x in rr:
        y=src[x['source_ns']];assert x['T_map_imu_diagnostic']==y['T_map_imu'] and x['split_checked']==('split' in y['geometry'])
    raw=list(p.rows(base/'bag'));assert p.fingerprint(raw)==q
    ticks=[(p.epoch(b),d) for n,d,b in raw if n==I]
    boot,(approval,approval_delivery),checks,maps,counts=qualify(rr,ticks)
    t0=boot['source_ns'];o=out/'M';o.mkdir()
    cfg=yaml.safe_load((base/'adapter.yaml').read_text());a=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert a['enable_map'] is False and a['enable_gnss'] is False and a['base']==[0.,0.,0.]
    ids=[f"split:{x['source_ns']}" for x in checks]
    a.update(enable_map=True,map_recorded_prior_only=True,map_fixture_only=False,map_anchor_mode='dataset_diagnostic',joint_map_enu_mode='off',map_anchor_boot_ns=t0,map_anchor_approval_ns=approval,map_anchor_asset_sha256=report['map_sha256'],map_anchor_seed_id=f"reference-seeded-geometry:{t0}",map_anchor_validation_ids=ids,map_b1_report_sha256=hc.sha(qual/'qualification.json'))
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(base/'core.yaml',o/'core.yaml')
    topics=(I,L,A,M)
    (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==I else 100,reliability='reliable',durability='volatile') for k in topics}))
    def odom(row,cov):
        T=np.array(row['T_map_imu_diagnostic']);pos=T[:3,3].tolist();ori=Rotation.from_matrix(T[:3,:3]).as_quat().tolist();b=cdr.encode(row['source_ns'],pos,ori,cov)
        decoded=deserialize_message(b,Odometry);assert decoded.header.frame_id=='prior_map' and decoded.child_frame_id=='imu' and p.epoch(b)==row['source_ns']
        return b,pos,ori
    b,_,_=odom(boot,[0.]*36);absolute=[(A,approval_delivery,b)];mr=[]
    for row,delivery in maps:
        b,pos,ori=odom(row,cdr.COV);absolute.append((M,delivery,b));mr.append(dict(source_ns=row['source_ns'],delivery_ns=delivery,record=dict(measurement=dict(position_m=pos,orientation_xyzw=ori))))
    data=sorted(raw+absolute,key=lambda x:(x[1],topics.index(x[0])));w=rb.SequentialWriter()
    w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
    for k in topics:w.create_topic(rb.TopicMetadata(id=0,name=k,type='sensor_msgs/msg/Imu' if k==I else 'nav_msgs/msg/Odometry',serialization_format='cdr'))
    for n,t,b in data:w.write(n,b,t)
    del w
    assert list(p.rows(o/'bag'))==data
    m=p.fingerprint(data);assert all(m[k]==q[k] for k in q);write(o/'input.json',m)
    br=dict(T_map_imu_at_bootstrap=boot['T_map_imu_diagnostic'],source_ns=t0,reference_derived_seed=True,prior_geometry_is_not_physically_certified=True,validation_ids=ids)
    plan=dict(dataset=dataset,bootstrap_ns=t0,approval_ns=approval,approval_delivery_ns=approval_delivery,clean_map_count=len(mr),dispositions=counts,reference_derived_seed=True,archive_pose_replay=True,synthetic_imu=False,formal_accuracy=False,promotion=False)
    write(o/'source.json',dict(arm='M050',source_bootstrap=br,map_rows=mr));write(o/'plan.json',plan)
    write(out/'prepare-report.json',dict(plan=plan,raw_sensor_CDR_exact_to_H0=True,raw_sensor_CDR_exact_H_M=True,core_sha256=hc.sha(base/'core.yaml'),original_reference_seed_not_an_independent_accuracy_test=True))
    print(plan,flush=True)
def audit(out):
    full=hc.native();base=out/'H';o=out/'M';hc.audit(base)
    q=r(o/'input.json');q0=r(base/'input.json');assert all(q[k]==q0[k] for k in q0)
    d=o/'run';s=r(d/'adapter_summary.json');src=r(o/'source.json');plan=r(o/'plan.json')
    assert p.fingerprint(p.rows(o/'bag'))==q and full.s.nsrows(d/'imu_received_ns.txt')==q[I]['header_ns']
    lio=full.traj(d/'lio_local.tum');tr=full.traj(d/'hf_local.tum');tr0=full.traj(base/'run/hf_local.tum')
    assert len(lio)==q[L]['count']==s['lio_received'] and np.max(abs(lio[:,0]-np.array(q[L]['header_ns'])*1e-9))<=1e-6
    buf,mx=full.factor_audit(d,s);A_,accepted,events,stats=full.map_audit(o,s,buf,src,plan)
    assert len(buf['GNSS_fixed'])==0 and len(buf['LioAbsolute'])>0 and not s['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
    h=r(base/'H0-report.json');maxgap=float(np.max(np.diff(tr[:,0])));maxstep=float(np.linalg.norm(np.diff(tr[:,1:4],axis=0),axis=1).max())
    # Only same-epoch H/M differences, no query reference alignment or accuracy claims.
    i,j=np.intersect1d(tr[:,0],tr0[:,0],return_indices=True)[1:]
    shift=np.linalg.norm(tr[i,1:4]-tr0[j,1:4],axis=1)
    result=dict(stage='Map-5-D-diagnostic-H-M-paired',dataset=plan['dataset'],actual_replay=True,sensor_CDR_equal=True,actual_H_factors=h['actual_graph_factors'],actual_M_factors={k:len(buf[k]) for k in ('LioAbsolute','MapAbsolute','GNSS_fixed')},map_actual_events=events,map_actual_input=plan['clean_map_count'],map_stats=stats,association_max_s=mx,H_max_gap_s=h['hf_max_output_gap_s'],M_max_gap_s=maxgap,H_max_step_m=h['hf_max_position_step_m'],M_max_step_m=maxstep,common_H_M_epochs=len(i),H_M_differences_rms_m=float(np.sqrt(np.mean(shift**2))) if len(i) else None,H_M_differences_not_accuracy=True,archive_reference_seed=True,physical_frame_not_certified=True,provisional_covariance=True,formal_accuracy=False,production_promotion=False)
    write(out/'pair-report.json',result);print(result,flush=True)
if __name__=='__main__':
    mode,*args=sys.argv[1:]
    if mode=='prepare':prepare(args[0],*map(Path,args[1:]))
    elif mode=='audit':audit(Path(args[0]))
    else:raise ValueError(mode)
