"""Live causal schedule arm, unchanged matcher and backend. Independent audit."""
import collections as C,csv,json,sys
from pathlib import Path
import numpy as np
from scheduler import config,Scheduler,fix_data,CASES
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3c'))
import spatial
j=spatial.j;p=j.p
COVERAGE_CASES={'balanced-52','balanced-26','historical-light','normal-priority-26'}
NORMAL='normal-priority-26'
sys.path.insert(0,str(U/'map3g'))
from anchor_consistency import compare as anchor_compare
def normal_geometry():
    sys.path.insert(0,str(U/'map3f'))
    import normal_retention as n
    return n
def coverage_geometry():
    sys.path.insert(0,str(U/'map3e'))
    import coverage_geometry as c
    return c

def prepare(o,prior,case):
    cfg=config(case)
    if cfg['map_case']=='tiles-75':spatial.prepare(o,prior,'tiles-75')
    elif cfg['map_case']==NORMAL:
        normal_geometry().prepare(o);j.prepare(o,prior)
    elif cfg['map_case'] in COVERAGE_CASES:
        coverage_geometry().prepare(o,cfg['map_case']);j.prepare(o,prior)
    else:j.prepare(o,prior)
    p.write(o/'scheduler-config.json',cfg)
def replay(o,case):
    cfg=p.read(o/'scheduler-config.json');assert cfg==config(case) and not (o/'map-availability.json').exists()
    if cfg['map_case']=='tiles-75':spatial.replay(o,'tiles-75')
    elif cfg['map_case']==NORMAL:
        normal_geometry().verify(o);j.replay(o,spatial.POLICY)
    elif cfg['map_case'] in COVERAGE_CASES:
        coverage_geometry().verify(o,cfg['map_case']);j.replay(o,spatial.POLICY)
    else:
        assert not (o/'spatial-map.json').exists()
        j.replay(o,spatial.POLICY)
def audit(o,case,geometry):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import NavSatFix
    cfg=config(case);assert p.read(o/'scheduler-config.json')==cfg
    if cfg['map_case']=='tiles-75':
        r=spatial.check_lock(spatial.verify(o,j.g.LOCK['map_sha256'],'tiles-75'),'tiles-75')
    elif cfg['map_case']==NORMAL:r=normal_geometry().verify(o)
    elif cfg['map_case'] in COVERAGE_CASES:r=coverage_geometry().verify(o,cfg['map_case'])
    else:r=None
    j.audit(o,spatial.POLICY)
    z=p.read(o/'JOINT-report.json');q=p.read(o/'bag-input.json')
    if r:
        assert p.read(o/'map-model.json')['selected_map_model']['points']==r['retained_points']
        z.update(spatial_map=r,spatial_retention_verified=True,matcher_loaded_retained_map_only=True)
    if cfg['map_case'] in COVERAGE_CASES:
        old_receipt=p.read(geometry/'arm/JOINT-report.json')
        assert old_receipt['stage']==('Map-3-F4' if cfg['map_case']==NORMAL else 'Map-3-E1') and old_receipt['passed'] and old_receipt['spatial_map']==r
        assert old_receipt['source_identity']==z['source_identity']
        z['anchor_consistency']=anchor_compare(geometry/'arm',o)
    gm=p.read(geometry/'arm/map-model.json');nm=p.read(o/'map-model.json')
    assert gm==nm, (gm,nm)
    src=p.read(o/'source.json')
    assert not src['query_truth_read']
    # Verify scheduler callback content against the exact original CDR tape.
    gl={};ll={}
    for n,_,b in p.rows(o/'bag'):
        if n==j.GNSS:
            v=deserialize_message(b,NavSatFix);gl[j.epoch(v)]=fix_data(v)
        elif n==j.LIO:
            v=deserialize_message(b,Odometry);ll[j.epoch(v)]=j.pose(v)
    assert list(gl)==q[j.GNSS]['header_ns'] and list(ll)==q[j.LIO]['header_ns']
    d=o/'run';log=[json.loads(l) for l in (d/'scheduler.jsonl').open()]
    assert [x['seq'] for x in log]==list(range(len(log)))
    sched=Scheduler(case,p.read(o/'georef.json'),j.A);dec={};gseen=[];lseen=[]
    for e in log:
        t=e['source_ns']
        if e['kind']=='gnss':
            assert e['data']==gl[t];gseen.append(t);sched.gnss(t,e['data'])
        elif e['kind']=='lio':
            T=np.array(e['T_lio_imu']);assert np.max(abs(T-ll[t]))<1e-12
            lseen.append(t);sched.lio(t,T)
        else:
            assert e['kind']=='decision' and t not in dec and e['imu_watermark_ns']>=t and t in ll and t in sched.lt
            a=sched.decide(t);assert a==e['decision'],(t,a,e['decision'])
            if a['latest_fix_ns'] is not None:assert a['latest_fix_ns']<=t and a['fix_age_ns']>=0
            if a['motion']:
                assert max(a['motion']['gnss_epochs_ns'])<=t and max(max(v) for v in a['motion']['lio_brackets_ns'])<=t
            dec[t]=a
    assert gseen==list(gl) and lseen==list(ll)
    rows=[json.loads(l) for l in (d/'producer.jsonl').open()];now={x['source_ns']:x for x in rows}
    old={x['source_ns']:x for x in map(json.loads,(geometry/'arm/run/producer.jsonl').open())}
    assert sorted(now)==sorted(old)==q[j.SCAN]['header_ns']
    assert set(dec)=={t for t,x in now.items() if x['reason']!='pending_deadline'}
    skipped={t for t,x in dec.items() if not x['attempt']};attempted=set(dec)-skipped
    assert skipped=={t for t,x in now.items() if x['reason']=='scheduled_skip'}
    assert skipped and len(attempted)>20
    assert all(now[t]['schedule']==dec[t] and 'geometry' not in now[t] and 'published_cdr_b64' not in now[t] for t in skipped)
    assert all(now[t]['reason'] in ('published','geometry_reject','deadline') for t in attempted)
    # Every comparable attempt must reproduce the same-geometry registration.
    common=0;diffs=[];matched_geom=0
    for t in attempted:
        x,y=now[t],old[t]
        if 'geometry' not in x or 'geometry' not in y:continue
        assert np.max(abs(np.array(x['seed_T_map_imu'])-np.array(y['seed_T_map_imu'])))<1e-10
        assert x['geometry']['reason']==y['geometry']['reason'],(t,x['geometry']['reason'],y['geometry']['reason'])
        matched_geom+=1
        if x['reason']==y['reason']=='published':
            diff=float(np.max(abs(np.array(x['T_map_imu'])-np.array(y['T_map_imu']))));assert diff<1e-9
            diffs.append(diff);common+=1
    assert matched_geom>20 and common>20
    with (d/'map_prior_decisions.csv').open() as f:accepted=[float(x['epoch']) for x in csv.DictReader(f) if x['event']=='submit']
    assert len(accepted)==z['actual_graph_factors']['MapAbsolute']
    skipped_us={round(t/1e3) for t in skipped}
    assert all(not any(round(t*1e6)+i in skipped_us for i in (-1,0,1)) for t in accepted)
    P=j.P;gap=P['largest_fixed_gap'];lo,hi=gap['previous_source_ns'],gap['source_ns']
    bound=[P['approval_ns']/1e9]+accepted+[P['end_imu_ns']/1e9];dt=np.diff(bound);assert np.min(dt)>=0
    cost=float(sum(x['compute_ms'] for x in rows if 'compute_ms' in x))
    oldcost=float(sum(x['compute_ms'] for x in old.values() if 'compute_ms' in x))
    oldattempts=sum('compute_ms' in x for x in old.values())
    assert oldcost>0 and oldattempts>0
    schedule=dict(case=case,all_scans=len(rows),decisions=len(dec),attempted=len(attempted),skipped=len(skipped),
        pending_deadline=len(rows)-len(dec),reasons=dict(C.Counter(x['reason'] for x in dec.values())),
        attempted_in_fixed_gap=sum(lo<t<hi for t in attempted),skipped_in_fixed_gap=sum(lo<t<hi for t in skipped),
        attempted_outside_fixed_gap=sum(not lo<t<hi for t in attempted),
        common_same_geometry_attempts=matched_geom,common_published=common,common_pose_delta_max=max(diffs),
        compute_total_ms=cost,reference_compute_total_ms=oldcost,reference_match_attempts=oldattempts,
        compute_total_ratio_vs_same_geometry=cost/oldcost,match_attempt_fraction_vs_same_geometry=len(attempted)/oldattempts,
        compute_wallclock_cross_runner_diagnostic_only=True,
        longest_map_factor_outage_s=float(max(dt)),all_gnss_callbacks_exact=True,all_lio_callbacks_exact=True,
        trace_causal_reproduction=True,known_fixed_gap_used_only_in_post_audit=True,no_skipped_map_emissions=True,
        fixed_only_tape_not_general_rtk_status=True,gnss_factor_filtering=False)
    z.update(stage='Map-3-G2' if cfg['map_case']==NORMAL else ('Map-3-F1' if cfg['map_case'] in COVERAGE_CASES else 'Map-3-D1'),scheduler_config=cfg,scheduler_diagnostic=schedule,scheduler_integrity_pass=True,
        map_model_same_as_control=True,original_all_scan_coverage_screen_pass=z['coverage_screen_pass'],
        attempted_publish_fraction=z['producer_published']/len(attempted),
        formal_accuracy_admission=False,promotion=False)
    p.write(o/'JOINT-report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':
    mode=sys.argv[1];o=Path(sys.argv[2])
    if mode=='prepare':prepare(o,Path(sys.argv[3]),sys.argv[4])
    elif mode=='replay':replay(o,sys.argv[3])
    else:assert mode=='audit';audit(o,sys.argv[3],Path(sys.argv[4]))


