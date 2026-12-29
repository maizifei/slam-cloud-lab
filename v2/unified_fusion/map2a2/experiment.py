"""Map-2-A2 matched prefix: H, recorded-map, live-map, live+explicit probes."""
import collections as C,csv,hashlib,json,shutil,sys
from pathlib import Path
import numpy as np,yaml
from scipy.spatial.transform import Rotation
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map2a1'))
import online as a
p=a.p;g=a.g
IMU,LIO,MAP,ANCHOR,GNSS,SCAN=a.IMU,a.LIO,a.MAP,a.ANCHOR,a.GNSS,a.SCAN
P=a.P;BOOT=a.BOOT
ARMS=('H','M-recorded','M-live','M-probe')
def native():
    sys.path.insert(0,str(U/'map1c3b3'))
    import full
    return full

def prepare(assets,out):
    import rosbag2_py as rb
    from rclpy.serialization import serialize_message,deserialize_message
    from nav_msgs.msg import Odometry
    from probe import fault_plan
    out.mkdir(parents=True);live=out/'live';a.prepare(assets,live)
    roster=p.read(live/'roster.json');q=p.read(live/'bag-input.json')
    a.receipt.tree(a.receipt.read(Path(__file__).with_name('ARTIFACT_LOCK.json'))['a1'],assets/'a1')
    old=p.read(assets/'a1/arm/bag-input.json')
    assert set(q)==set(old) and all(q[k]['header_ns']==old[k]['header_ns'] and q[k]['count']==old[k]['count'] for k in q)
    assert all(q[k]==old[k] for k in (IMU,LIO))
    # Independent reserialization can change CDR padding; exact decoded XYZ and
    # anchor semantics are already checked in A1.prepare, same-round bytes are frozen.
    cross_run_cdr={k:q[k]['sha256']==old[k]['sha256'] for k in (ANCHOR,SCAN)}
    assert p.read(assets/'a1/arm/report.json')['passed'] and roster==p.read(assets/'a1/arm/roster.json')
    fixed=g.fetch('fixed',assets);g.ck(fixed/'map-replay.json',BOOT['map_tape_sha256'])
    tape=g.read(fixed/'map-replay.json')
    recorded=[x for x in tape['maps'] if int(x['delivery_ns'])<=P['end_imu_ns']]
    assert [int(x['source_ns']) for x in recorded]==[x['source_ns'] for x in roster]
    assert all(x['record']['source_cloud_sha256']==y['scan_sha256'] and not x['record']['fusion_eligible'] and x['record']['covariance_status']=='unqualified' for x,y in zip(recorded,roster))
    raw=list(p.rows(live/'bag'))
    assert p.fingerprint(raw)==q
    ss=[x for x in raw if x[0] in (IMU,LIO)]
    anchor=[x for x in raw if x[0]==ANCHOR];assert len(anchor)==1
    maps=[]
    for x in recorded:
        t=int(x['source_ns']);r=int(x['delivery_ns']);v=x['record']['measurement']
        T=g.pose(v['position_m']+v['orientation_xyzw'])
        msg=a.odom(t,T);b=serialize_message(msg);assert deserialize_message(b,Odometry)==msg
        maps.append((MAP,r,b))
    for key,data,arm in [('H',ss,'H'),('M-recorded',ss+anchor+maps,'M050')]:
        o=out/key;o.mkdir();priority={IMU:0,LIO:1,ANCHOR:2,MAP:3}
        data=sorted(data,key=lambda x:(x[1],priority[x[0]]));topics=tuple(k for k in priority if any(x[0]==k for x in data))
        w=rb.SequentialWriter();w.open(rb.StorageOptions(uri=str(o/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
        for k in topics:w.create_topic(rb.TopicMetadata(id=0,name=k,type='nav_msgs/msg/Odometry' if k==MAP else a.SPECS[k],serialization_format='cdr'))
        for k,r,b in data:w.write(k,b,r)
        del w
        assert list(p.rows(o/'bag'))==data
        f=p.fingerprint(data);assert all(f[k]==q[k] for k in (IMU,LIO))
        if ANCHOR in f:assert f[ANCHOR]==q[ANCHOR] and f[MAP]['header_ns']==[int(x['source_ns']) for x in recorded]
        p.write(o/'input.json',f)
        p.write(o/'source.json',dict(arm=arm,source_bootstrap=BOOT if arm=='M050' else None,map_rows=recorded if arm=='M050' else []))
        p.write(o/'plan.json',dict(P,clean_map_count=len(recorded) if arm=='M050' else 0))
        cfg=yaml.safe_load((live/'adapter.yaml').read_text());v=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
        v.update(enable_map=arm=='M050',map_recorded_prior_only=arm=='M050',output_dir='REPLAY_OUTPUT_DIR')
        if arm=='H':v.pop('map_b1_report_sha256',None)
        (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));shutil.copyfile(live/'core.yaml',o/'core.yaml')
        (o/'qos.yaml').write_text(yaml.safe_dump({k:dict(history='keep_last',depth=512 if k==IMU else 100,reliability='reliable',durability='volatile') for k in topics}))
    plan=fault_plan(roster)
    p.write(out/'plan.json',dict(stage='Map-2-A2',all_sensor_CDR_exact=True,A1_sensor_CDR_exact=True,A1_independently_serialized_CDR_match=cross_run_cdr,common_scan_epochs=len(roster),
          recorded_source_hashes_exact=True,raw_scan_tape_same_for_live_probe=True,fault_plan=plan,query_truth_read=False,promotion=False))
    p.write(live/'fault-plan.json',plan)
    for o in (live,out/'H',out/'M-recorded'):
        p.write(o/'INPUT_RECEIPT.json',dict(files={x.relative_to(o).as_posix():a.receipt.sha(x) for x in sorted(o.rglob('*')) if x.is_file()}))

def common(o,q,summary):
    f=native();d=o/'run'
    assert f.s.nsrows(d/'imu_received_ns.txt')==q[IMU]['header_ns']
    tr=f.traj(d/'hf_local.tum');lio=f.traj(d/'lio_local.tum')
    assert len(lio)==summary['lio_received']==638 and np.max(abs(lio[:,0]-np.array(q[LIO]['header_ns'])*1e-9))<=1e-6
    assert p.compact({k:q[k] for k in (IMU,LIO)})==P['imu_lio_fingerprints']
    assert summary['lio_pending_at_shutdown']==0 and summary['lio_submitted']==635
    assert all(summary[k]==0 for k in ('gnss_seen','gnss_submitted','gnss_admitted','global_samples','gnss_pending_at_shutdown'))
    assert not summary['heading_locked'] and not (d/'gnss_received_ns.txt').exists()
    assert len(tr)>1200 and tr[-1,0]-tr[0,0]>P['prefix_duration_s']-3 and np.max(np.diff(tr[:,0]))<.2
    buf,mx=f.factor_audit(d,summary)
    return tr,buf,mx

def anchor(o):
    f=native();d=o/'run';rows=f.s.csvrows(d/'map_prior_anchor.csv')
    assert [x['event'] for x in rows]==['capture','received','bound'] and all(int(x['source_ns'])==P['bootstrap_ns'] for x in rows)
    c,z,b=rows;W,M,A=map(f.m.pose_row,rows);t=P['bootstrap_ns']*1e-9
    assert float(c['lo_s'])<=t<=float(c['hi_s']) and 0<float(c['hi_s'])-float(c['lo_s'])<=.075
    assert float(c['state_s'])<P['approval_ns']*1e-9 and abs(float(b['state_s'])-P['approval_ns']*1e-9)<=.075
    assert np.max(abs(M-np.array(BOOT['T_map_imu_at_bootstrap'])))<1e-8 and np.max(abs(A@W-M))<1e-8
    return A

def audit_control(o,arm):
    f=native();q=p.read(o/'input.json');d=o/'run';s=p.read(d/'adapter_summary.json')
    A,accepted,events,stats=f.map_audit(o,s,common(o,q,s)[1],p.read(o/'source.json'),p.read(o/'plan.json'))
    if arm=='M-recorded':assert len(accepted)==39 and events=={'submit':39}
    else:assert A is None and not (d/'map_prior_anchor.csv').exists()
    return dict(T_map_world=A.tolist() if A is not None else None,map_events=events,innovation=stats,map_factors=len(accepted))

def audit_probe(o):
    from probe import fault_plan
    f=native();d=o/'run';q=p.read(o/'bag-input.json');cb=p.read(o/'producer-callbacks.json')
    roster=p.read(o/'roster.json');wanted=[x['source_ns'] for x in roster];faults=fault_plan(roster);assert faults==p.read(o/'fault-plan.json')
    kind={x['source_ns']:x['kind'] for x in faults}
    assert cb['imu']==q[IMU]['header_ns'] and cb['lio']==q[LIO]['header_ns'] and cb['scan']==wanted==q[SCAN]['header_ns'] and cb['anchor']==[P['bootstrap_ns']] and not cb['pending'] and not cb['inflight']
    rows=[json.loads(x) for x in (d/'producer.jsonl').read_text().splitlines()]
    assert sorted(x['source_ns'] for x in rows)==wanted and len(rows)==len(wanted)
    expected={'no_overlap':'geometry_reject','worker_delay':'deadline','missing_seed':'pending_deadline','innovation':'probe_publish_innovation','duplicate':'published','clean':'published'}
    for x in rows:
        k=kind.get(x['source_ns'],'clean');assert x['probe']==k and x['reason']==expected[k],x
        if k=='no_overlap':assert x['geometry']['reason'] in ('rank','rank_final')
        if k=='worker_delay':assert x['geometry']['reason']=='accepted' and x['compute_ms']>=480 and x['callback_to_decision_ms']>=480
        if k=='missing_seed':assert not x['exact_seed_available']
        if 'publish_copies' in x:
            assert x['seed_lio_ns']==x['source_ns'] and 0<=x['source_age_ms']<=400 and x['callback_to_decision_ms']<=400
            assert x['geometry']['reason']=='accepted' and x['publish_copies']==(2 if k=='duplicate' else 1)
            pos=np.array(x['T_map_imu'])[:3,3];m=np.array(x['matched_T_map_imu'])[:3,3]
            assert np.max(abs(pos-m-(np.array([5.,0.,0.]) if k=='innovation' else 0)))<1e-12
    published=[x for x in rows if 'publish_copies' in x];sent=[x['source_ns'] for x in published for _ in range(x['publish_copies'])]
    assert len(published)==36 and len(sent)==37 and sent==sorted(sent)
    assert f.s.nsrows(d/'map_prior_received_ns.txt')==sent
    s=p.read(d/'adapter_summary.json');tr,buf,mx=common(o,q,s);A=anchor(o)
    dec=f.s.csvrows(d/'map_prior_decisions.csv');events=C.Counter(x['event'] for x in dec)
    assert len(dec)==s['map_seen']==37 and s['map_pending']==0 and s['map_submitted']==35 and s['map_rejected']==2
    assert events=={'submit':35,'nonmonotonic':1,'innovation':1},events
    want=C.Counter((round(x['source_ns']/1e3),'innovation' if x['probe']=='innovation' else 'submit') for x in published)
    want.update((round(x['source_ns']/1e3),'nonmonotonic') for x in published if x['publish_copies']==2)
    # Compare each reason's epochs independently with inherited 1 us log rounding.
    for event in events:f.epochs_match([round(float(x['epoch'])*1e6) for x in dec if x['event']==event],[t for (t,k),n in want.items() if k==event for _ in range(n)])
    ok=[x for x in dec if x['event']=='submit'];f.epochs_match(buf['MapAbsolute'],[round(float(x['epoch'])*1e6) for x in ok])
    pos={round(x['source_ns']/1e3):x['position_m'] for x in published}
    for x in ok:
        assert 0<=float(x['process_state'])-float(x['epoch'])<=.5 and abs(float(x['witness'])-float(x['epoch']))<=.0250001
        assert abs(float(x['sigma_pos'])-.5)<1e-12 and abs(float(x['sigma_rot'])-.2)<1e-12
        t=round(float(x['epoch'])*1e6);k=min((t-1,t,t+1),key=lambda n:0 if n in pos else 1);assert k in pos
        expected=A[:3,:3].T@(np.array(pos[k])-A[:3,3]);assert np.max(abs(expected-np.array([float(x[a]) for a in ('zx','zy','zz')])))<1e-7
    innov=f.s.csvrows(d/'map_prior_innovation.csv');assert len(innov)==36 and sum(int(x['pass']) for x in innov)==35
    bad=[x for x in innov if not int(x['pass'])];assert len(bad)==1 and float(bad[0]['position_m'])>.75
    assert abs(float(bad[0]['epoch'])-next(x['source_ns'] for x in faults if x['kind']=='innovation')/1e9)<1e-6
    assert all(bool(int(x['pass']))==(float(x['position_m'])<=.75 and float(x['rotation_rad'])<=.3) for x in innov)
    # Every injected fault must be followed by normal accepted factors at the next scheduled scan.
    # duplicate epoch itself has exactly one genuine submission.
    actual=[round(float(x['epoch'])*1e6) for x in ok]
    for fault in faults:
        t=round(wanted[fault['index']+1]/1e3);assert any(abs(t-u)<=1 for u in actual)
    return dict(T_map_world=A.tolist(),map_events=dict(events),map_factors=len(ok),
        producer_decisions=dict(C.Counter(x['reason'] for x in rows)),fault_plan=faults,
        all_five_faults_accounted=True,next_scan_submitted_after_every_probe=True,innovation_rejection_m=float(bad[0]['position_m']))

def replay(o,arm):
    assert arm in ARMS
    receipt=p.read(o/'INPUT_RECEIPT.json')
    actual={x.relative_to(o).as_posix():a.receipt.sha(x) for x in sorted(o.rglob('*')) if x.is_file() and x.name!='INPUT_RECEIPT.json'}
    assert receipt['files']==actual
    if arm in ('H','M-recorded'):native().replay(o)
    else:
        cfg=yaml.safe_load((o/'adapter.yaml').read_text())
        cfg['/rtk_hf_estimator']['ros__parameters']['adapter']['output_dir']=str((o/'run').resolve())
        (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));(o/'map.pcd').chmod(0o444)
        if arm=='M-live':a.replay(o)
        else:
            from probe import replay_probe
            replay_probe(o)

def audit(o,arm):
    f=native();d=o/'run';summary=p.read(d/'adapter_summary.json')
    if arm in ('H','M-recorded'):
        q=p.read(o/'input.json');extra=audit_control(o,arm)
    else:
        q=p.read(o/'bag-input.json')
        if arm=='M-live':
            a.audit(o);r=p.read(o/'report.json');assert r['producer_published']==39 and r['actual_graph_factors']['MapAbsolute']==39
            extra=dict(T_map_world=r['T_map_world'],map_events=r['map_events'],map_factors=39,
                producer_decisions=r['producer_decisions'],compute_ms=r['compute_ms'],callback_to_decision_ms=r['callback_to_decision_ms'],source_age_ms=r['source_age_ms'])
        else:extra=audit_probe(o)
    tr,buf,mx=common(o,q,summary)
    cfg=yaml.safe_load((o/'adapter.yaml').read_text());cfg['/rtk_hf_estimator']['ros__parameters']['adapter'].pop('output_dir')
    report=dict(stage='Map-2-A2',arm=arm,passed=True,core_sha256=p.sha(o/'core.yaml'),normalized_adapter=cfg,sensor_CDR=p.compact({k:q[k] for k in (IMU,LIO)}),
        anchor_CDR=p.compact({ANCHOR:q[ANCHOR]}) if ANCHOR in q else None,scan_CDR=p.compact({SCAN:q[SCAN]}) if SCAN in q else None,
        actual_graph_factors={k:len(buf[k]) for k in ('LioAbsolute','MapAbsolute','GNSS_fixed')},graph_association_max_s=mx,
        hf_samples=len(tr),hf_span_s=float(tr[-1,0]-tr[0,0]),query_truth_read=False,formal_accuracy_admission=False,promotion=False,**extra)
    p.write(o/'A2-report.json',report);print(json.dumps(report,indent=2))

def compare(root,out):
    f=native();paths={arm:root/arm/'arm' for arm in ARMS}
    reports={arm:p.read(o/'A2-report.json') for arm,o in paths.items()};assert all(x['passed'] for x in reports.values())
    assert all(x['sensor_CDR']==P['imu_lio_fingerprints'] for x in reports.values())
    assert reports['M-live']['scan_CDR']==reports['M-probe']['scan_CDR'] and reports['M-recorded']['anchor_CDR']==reports['M-live']['anchor_CDR']==reports['M-probe']['anchor_CDR']
    assert len({x['core_sha256'] for x in reports.values()})==1
    assert reports['M-live']['normalized_adapter']==reports['M-recorded']['normalized_adapter']==reports['M-probe']['normalized_adapter']
    h=json.loads(json.dumps(reports['M-live']['normalized_adapter']))
    ac=h['/rtk_hf_estimator']['ros__parameters']['adapter'];ac.update(enable_map=False,map_recorded_prior_only=False);ac.pop('map_b1_report_sha256')
    assert h==reports['H']['normalized_adapter']
    tr={arm:f.traj(o/'run/hf_local.tum') for arm,o in paths.items()}
    bind={k:np.array(reports[k]['T_map_world']) for k in ARMS if k!='H'}
    bindmax=max(float(np.max(abs(v-bind['M-live']))) for v in bind.values());assert bindmax<1e-5
    def stats(v):
        v=np.array(v);assert len(v) and np.isfinite(v).all()
        return dict(n=len(v),rms=float(np.sqrt(np.mean(v*v))),p95=float(np.percentile(v,95)),max=float(v.max()))
    def pair(u,v):
        x,y=tr[u],tr[v];t,ix,iy=np.intersect1d(x[:,0],y[:,0],return_indices=True)
        assert len(t)>=.95*min(len(x),len(y))
        d=x[ix,1:4]-y[iy,1:4]
        dr=(Rotation.from_quat(x[ix,4:]).inv()*Rotation.from_quat(y[iy,4:])).magnitude()
        def section(mask):
            return dict(xyz_m=stats(np.linalg.norm(d[mask],axis=1)),rotation_deg=stats(np.rad2deg(dr[mask]))) if mask.any() else None
        pre=t<P['approval_ns']/1e9
        assert pre.sum()>300 and np.linalg.norm(d[pre],axis=1).max()<.10
        return dict(common_epochs=len(t),pre_anchor=section(pre),post_anchor=section(~pre),whole=section(np.ones(len(t),bool)))
    pairs={a+'__vs__'+b:pair(a,b) for a,b in [('M-recorded','H'),('M-live','H'),('M-live','M-recorded'),('M-probe','M-live')]}
    old=p.read(paths['M-recorded']/'source.json')['map_rows']
    live=[json.loads(x) for x in (paths['M-live']/'run/producer.jsonl').read_text().splitlines()]
    assert [x['source_ns'] for x in live]==[int(x['source_ns']) for x in old] and all(x['reason']=='published' for x in live)
    dp=[];dr=[];ages=[]
    for x,y in zip(live,old):
        z=y['record']['measurement'];assert x['source_scan_sha256']==y['record']['source_cloud_sha256']
        dp.append(np.linalg.norm(np.array(x['position_m'])-z['position_m']))
        dr.append(np.rad2deg((Rotation.from_matrix(np.array(x['T_map_imu'])[:3,:3]).inv()*Rotation.from_quat(z['orientation_xyzw'])).magnitude()))
        ages.append((int(y['delivery_ns'])-int(y['source_ns']))/1e6)
    probe=[json.loads(x) for x in (paths['M-probe']/'run/producer.jsonl').read_text().splitlines()]
    # On non-injected epochs, same source/seed and matcher should reproduce the clean geometry, not necessarily wall-time.
    for x,y in zip(live,probe):
        assert x['source_ns']==y['source_ns']
        if y['probe']=='clean':
            assert x['source_scan_sha256']==y['source_scan_sha256'] and np.max(abs(np.array(x['seed_T_map_imu'])-y['seed_T_map_imu']))<1e-10
            assert np.max(abs(np.array(x['T_map_imu'])-y['T_map_imu']))<1e-5
    continuity={k:stats(np.linalg.norm(np.diff(x[:,1:4],axis=0),axis=1)) for k,x in tr.items()}
    result=dict(stage='Map-2-A2',passed=True,arm_reports=reports,same_sensor_CDR=True,same_live_scan_CDR=True,
        same_map_anchor_CDR=True,max_binding_difference=bindmax,paired_raw_HF_world=pairs,raw_HF_steps_m=continuity,
        same_source_observation_disagreement=dict(count=39,position_m=stats(dp),rotation_deg=stats(dr),recorded_delivery_age_ms=stats(ages)),
        no_query_truth=True,comparison_not_accuracy=True,formal_accuracy_admission=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);p.write(out,result);print(json.dumps(result,indent=2))
if __name__=='__main__':
    mode=sys.argv[1]
    if mode in ('replay','audit'):{'replay':replay,'audit':audit}[mode](Path(sys.argv[2]),sys.argv[3])
    else:{'prepare':prepare,'compare':compare}[mode](*map(Path,sys.argv[2:]))
