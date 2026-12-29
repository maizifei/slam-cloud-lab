"""Complete source-identical map-only HF sequence and two independent live repeat arms."""
import collections as C,json,shutil,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
import online_full as a
p=a.p;g=a.g;U=a.U
IMU,LIO,MAP,ANCHOR,GNSS,SCAN=a.IMU,a.LIO,a.MAP,a.ANCHOR,a.GNSS,a.SCAN
P=a.P;BOOT=a.BOOT
ARMS=('H','M-recorded','M-live-1','M-live-2')
HERE=Path(__file__).resolve().parent
def native():
    sys.path.insert(0,str(U/'map1c3b3'))
    import full
    return full

def prepare(assets,out):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message,deserialize_message
    from nav_msgs.msg import Odometry
    out.mkdir(parents=True)
    # Only the accepted, separately archived summary is used here, not its trajectories or truth.
    a.receipt.tree(a.receipt.read(HERE/'ARTIFACT_LOCK.json')['a2_pair'],assets/'a2_pair')
    pair=p.read(assets/'a2_pair/paired-report.json')
    assert p.sha(assets/'a2_pair/paired-report.json')==p.read(HERE/'A2_ACCEPTANCE.json')['pair_report_sha256']
    assert pair['passed'] and pair['same_sensor_CDR'] and pair['same_live_scan_CDR'] and pair['same_map_anchor_CDR']
    assert pair['arm_reports']['M-probe']['all_five_faults_accounted'] and pair['arm_reports']['M-probe']['next_scan_submitted_after_every_probe']
    live=out/'live';a.prepare(assets,live)
    roster=p.read(live/'roster.json');q=p.read(live/'bag-input.json')
    fixed=g.fetch('fixed',assets);g.ck(fixed/'map-replay.json',BOOT['map_tape_sha256'])
    tape=g.read(fixed/'map-replay.json');recorded=tape['maps'];assert len(recorded)==547
    by={x['source_ns']:x for x in roster};tt=[int(x['source_ns']) for x in recorded]
    assert len(by)==562 and len(tt)==len(set(tt)) and set(tt).issubset(by)
    assert all(x['record']['source_cloud_sha256']==by[int(x['source_ns'])]['scan_sha256'] and not x['record']['fusion_eligible'] and x['record']['covariance_status']=='unqualified' for x in recorded)
    raw=list(p.rows(live/'bag'));assert p.fingerprint(raw)==q
    ss=[x for x in raw if x[0] in (IMU,LIO)];anchor=[x for x in raw if x[0]==ANCHOR];assert len(anchor)==1
    maps=[]
    for x in recorded:
        t=int(x['source_ns']);r=int(x['delivery_ns']);v=x['record']['measurement']
        T=g.pose(v['position_m']+v['orientation_xyzw']);msg=a.odom(t,T);b=serialize_message(msg)
        assert deserialize_message(b,Odometry)==msg;maps.append((MAP,r,b))
    for key,data,arm in [('H',ss,'H'),('M-recorded',ss+anchor+maps,'M050')]:
        o=out/key;o.mkdir();priority={IMU:0,LIO:1,ANCHOR:2,MAP:3}
        data=sorted(data,key=lambda x:(x[1],priority[x[0]]));topics=tuple(k for k in priority if any(x[0]==k for x in data))
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for k in topics:w.create_topic(rb.TopicMetadata(id=0,name=k,type='nav_msgs/msg/Odometry' if k==MAP else a.SPECS[k],serialization_format='cdr'))
        for k,r,b in data:w.write(k,b,r)
        del w
        assert list(p.rows(o/'bag'))==data
        f=p.fingerprint(data);assert all(f[k]==q[k] for k in (IMU,LIO))
        if ANCHOR in f:assert f[ANCHOR]==q[ANCHOR] and f[MAP]['header_ns']==tt
        p.write(o/'input.json',f)
        p.write(o/'source.json',dict(arm=arm,source_bootstrap=BOOT if arm=='M050' else None,map_rows=recorded if arm=='M050' else []))
        p.write(o/'plan.json',dict(P,clean_map_count=len(recorded) if arm=='M050' else 0))
        cfg=yaml.safe_load((live/'adapter.yaml').read_text());v=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        v.update(enable_map=arm=='M050',map_recorded_prior_only=arm=='M050',output_dir='REPLAY_OUTPUT_DIR')
        if arm=='H':v.pop('map_b1_report_sha256',None)
        (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(live/'core.yaml',o/'core.yaml')
        (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in topics}))
    p.write(out/'plan.json',dict(stage='Map-2-B1',duration_s=P['full_duration_s'],same_sensor_CDR=True,expected_scans=562,
        archived_observations=547,common_source_epochs=547,additional_live_attempts=15,additional_source_ns=sorted(set(by)-set(tt)),
        frozen_roster=[x['source_ns'] for x in roster],query_truth_read=False,promotion=False))
    for o in (live,out/'H',out/'M-recorded'):
        p.write(o/'INPUT_RECEIPT.json',dict(files={x.relative_to(o).as_posix():a.receipt.sha(x) for x in sorted(o.rglob('*')) if x.is_file()}))

def common(o,q,summary):
    f=native();d=o/'run'
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns']
    tr=f.traj(d/'hf_local.tum');lio=f.traj(d/'lio_local.tum')
    assert len(lio)==summary['lio_received']==5867 and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    assert p.compact({k:q[k] for k in (IMU,LIO)})==P['imu_lio_fingerprints']
    assert summary['lio_pending_at_shutdown']==0 and summary['lio_submitted']==5864
    assert all(summary[k]==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown'))
    assert not summary['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
    assert len(tr)>11000 and tr[-1,0]-tr[0,0]>P['full_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    buf,mx=f.factor_audit(d,summary);return tr,buf,mx

def replay(o,arm):
    assert arm in ARMS
    receipt=p.read(o/'INPUT_RECEIPT.json');actual={x.relative_to(o).as_posix():a.receipt.sha(x) for x in sorted(o.rglob('*')) if x.is_file() and x.name!='INPUT_RECEIPT.json'}
    assert receipt['files']==actual
    if arm in ('H','M-recorded'):native().replay(o)
    else:
        cfg=yaml.safe_load((o/'adapter.yaml').read_text())
        cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str((o/'run').resolve())
        (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));(o/'map.pcd').chmod(0o444);a.replay(o)

def audit(o,arm):
    f=native();d=o/'run';s=p.read(d/'adapter_summary.json')
    if arm in ('H','M-recorded'):
        q=p.read(o/'input.json');tr,buf,mx=common(o,q,s)
        A,accepted,events,stats=f.map_audit(o,s,buf,p.read(o/'source.json'),p.read(o/'plan.json'))
        if arm=='M-recorded':assert len(accepted)==547 and events=={'submit':547}
        else:assert A is None and not (d/'map_prior_anchor.csv').exists()
        extra=dict(T_map_world=A.tolist() if A is not None else None,map_events=events,innovation=stats,map_factors=len(accepted))
    else:
        q=p.read(o/'bag-input.json')
        # Always preserve the full native report when coverage screen fails.
        a.audit(o);r=p.read(o/'report.json');tr,buf,mx=common(o,q,s)
        extra=dict(T_map_world=r['T_map_world'],map_events=r['map_events'],map_factors=r['actual_graph_factors']['MapAbsolute'],
            producer_published=r['producer_published'],expected_scans=562,producer_decisions=r['producer_decisions'],
            coverage=r['coverage'],coverage_screen_pass=r['coverage_screen_pass'],innovation=r['innovation'],compute_ms=r['compute_ms'],callback_to_decision_ms=r['callback_to_decision_ms'],source_age_ms=r['source_age_ms'])
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());cfg['/rtk_hf_estimator']['ros__parameters']['adapter'].pop('output_dir')
    report=dict(stage='Map-2-B1',arm=arm,passed=True,core_sha256=p.sha(o/'core.yaml'),normalized_adapter=cfg,
        sensor_CDR=p.compact({k:q[k] for k in (IMU,LIO)}),anchor_CDR=p.compact({ANCHOR:q[ANCHOR]}) if ANCHOR in q else None,
        scan_CDR=p.compact({SCAN:q[SCAN]}) if SCAN in q else None,
        actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','MapAbsolute','GNSS_fixed')},graph_association_max_s=mx,
        hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),query_truth_read=False,formal_accuracy_admission=False,promotion=False,**extra)
    p.write(o/'B1-report.json',report);print(json.dumps(report,indent=2))

def read_producer(path):
    a=[json.loads(x) for x in path.read_text().splitlines()]
    assert len(a)==562 and len({x['source_ns'] for x in a})==562
    return {x['source_ns']:x for x in a}

def stats(v):
    v=np.array(v);assert len(v) and np.isfinite(v).all()
    return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.percentile(v,95)),max=float(v.max()))

def compare(root,out):
    f=native();paths={arm:root/arm/'arm' for arm in ARMS}
    reports={arm:p.read(o/'B1-report.json') for arm,o in paths.items()};assert all(x['passed'] for x in reports.values())
    assert all(x['sensor_CDR']==P['imu_lio_fingerprints'] for x in reports.values())
    assert reports['M-live-1']['scan_CDR']==reports['M-live-2']['scan_CDR']
    assert reports['M-recorded']['anchor_CDR']==reports['M-live-1']['anchor_CDR']==reports['M-live-2']['anchor_CDR']
    assert len({x['core_sha256'] for x in reports.values()})==1
    assert reports['M-live-1']['normalized_adapter']==reports['M-recorded']['normalized_adapter']==reports['M-live-2']['normalized_adapter']
    h=json.loads(json.dumps(reports['M-live-1']['normalized_adapter']))
    ac=h['/rtk_hf_estimator']['ros__parameters']['adapter'];ac.update(enable_map=False,map_recorded_prior_only=False);ac.pop('map_b1_report_sha256')
    assert h==reports['H']['normalized_adapter']
    tr={arm:f.traj(o/'run/hf_local.tum') for arm,o in paths.items()}
    bind={k:np.array(reports[k]['T_map_world']) for k in ARMS if k!='H'}
    bindmax=max(float(np.max(abs(v-bind['M-live-1']))) for v in bind.values());assert bindmax<1e-5
    def pair(u,v):
        x,y=tr[u],tr[v];t,ix,iy=np.intersect1d(x[:,0],y[:,0],return_indices=True)
        assert len(t)>=.95*min(len(x),len(y));d=x[ix,1:4]-y[iy,1:4]
        dr=(Rotation.from_quat(x[ix,4:]).inv()*Rotation.from_quat(y[iy,4:])).magnitude()
        def section(mask):return dict(xyz_m=stats(np.linalg.norm(d[mask],axis=1)),rotation_deg=stats(np.rad2deg(dr[mask]))) if mask.any() else None
        pre=t<P['approval_ns']/1e9;assert pre.sum()>300 and np.linalg.norm(d[pre],axis=1).max()<.1
        return dict(common_epochs=len(t),pre_anchor=section(pre),post_anchor=section(~pre),whole=section(np.ones(len(t),bool)))
    pairs={u+'__vs__'+v:pair(u,v) for u,v in [('M-recorded','H'),('M-live-1','H'),('M-live-2','H'),('M-live-1','M-recorded'),('M-live-2','M-recorded'),('M-live-2','M-live-1')]}
    old={int(x['source_ns']):x for x in p.read(paths['M-recorded']/'source.json')['map_rows']};assert len(old)==547
    live={k:read_producer(paths[k]/'run/producer.jsonl') for k in ('M-live-1','M-live-2')}
    assert set(live['M-live-1'])==set(live['M-live-2']) and set(old).issubset(live['M-live-1'])
    extra=set(live['M-live-1'])-set(old);assert len(extra)==15
    compare_observations={}
    for k,rows in live.items():
        sent={t:x for t,x in rows.items() if x['reason']=='published'}
        dp=[];dr=[];ts=sorted(set(sent)&set(old))
        for t in ts:
            x,y=sent[t],old[t];z=y['record']['measurement'];assert x['source_scan_sha256']==y['record']['source_cloud_sha256']
            dp.append(np.linalg.norm(np.array(x['position_m'])-z['position_m']))
            dr.append(np.rad2deg((Rotation.from_matrix(np.array(x['T_map_imu'])[:3,:3]).inv()*Rotation.from_quat(z['orientation_xyzw'])).magnitude()))
        compare_observations[k]=dict(archived_denominator=547,matched_published=len(ts),position_m=stats(dp),rotation_deg=stats(dr),
            additional_15_decisions=dict(C.Counter(rows[t]['reason'] for t in extra)),
            additional_15_actual_map_factors=sum(any(abs(float(z['epoch'])-t/1e9)<=1e-6 and z['event']=='submit' for z in f.s.csvrows(paths[k]/'run/map_prior_decisions.csv')) for t in extra))
    x,y=live['M-live-1'],live['M-live-2'];both=[t for t in x if x[t]['reason']==y[t]['reason']=='published']
    delta=[np.max(abs(np.array(x[t]['T_map_imu'])-y[t]['T_map_imu'])) for t in both]
    assert both and max(delta)<1e-5
    repeat=dict(both_published=len(both),same_decisions=sum(x[t]['reason']==y[t]['reason'] for t in x),
        matrix_difference_max=float(max(delta)),different_runner_timing_not_ranked=True)
    continuity={k:stats(np.linalg.norm(np.diff(x[:,1:4],axis=0),axis=1)) for k,x in tr.items()}
    result=dict(stage='Map-2-B1',passed=True,arm_reports=reports,same_sensor_CDR=True,same_live_scan_CDR=True,same_map_anchor_CDR=True,
        max_binding_difference=bindmax,paired_raw_HF_world=pairs,raw_HF_steps_m=continuity,source_observations=compare_observations,
        live_repeatability=repeat,live_coverage_screen_pass_all=all(reports[k]['coverage_screen_pass'] for k in live),expected_scans=562,archived_observations=547,additional_live_epochs=sorted(extra),
        no_query_truth=True,comparison_not_accuracy=True,formal_accuracy_admission=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);p.write(out,result);print(json.dumps(result,indent=2))
if __name__=='__main__':
    mode=sys.argv[1]
    if mode in ('replay','audit'):{'replay':replay,'audit':audit}[mode](Path(sys.argv[2]),sys.argv[3])
    else:{'prepare':prepare,'compare':compare}[mode](*map(Path,sys.argv[2:]))
