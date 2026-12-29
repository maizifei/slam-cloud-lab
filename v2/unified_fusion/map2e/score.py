"""Evaluator-only C2 comparison against original locked four-arm B2 results."""
import collections as C,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent;ROOT=U.parents[1]
sys.path.insert(0,str(U/'map1c3c'))
import evaluate as c
sys.path.insert(0,str(U/'map2c'))
from recover import paired,stats
p=c.previous;source=c.source;read=c.read
POLICIES=('K6','K12-K6-guard','MS12-6','K12-MS-guard')
def gaps(rows,valid):
    t=sorted(valid);all_t=sorted(rows)
    assert t and set(t).issubset(all_t)
    runs=[];start=None
    for i,x in enumerate(all_t+[None]):
        if x is not None and x not in valid:
            if start is None:start=i
        elif start is not None:
            runs.append(dict(count=i-start,start_ns=all_t[start],end_ns=all_t[i-1],duration_s=(all_t[i-1]-all_t[start])*1e-9));start=None
    return dict(total=len(t),fraction=len(t)/len(all_t),longest_rejected_run=max(runs,key=lambda x:x['duration_s']) if runs else None,
        max_between_valid_s=max((b-a)*1e-9 for a,b in zip(t,t[1:])) if len(t)>1 else None,
        first_valid_delay_s=(t[0]-all_t[0])*1e-9,last_valid_tail_s=(all_t[-1]-t[-1])*1e-9)
def graph_epochs(arm,rows):
    with (arm/'run/map_prior_decisions.csv').open() as file:r=list(csv.DictReader(file))
    submitted=[x for x in r if x['event']=='submit'];by={round(t/1e3):t for t in rows if rows[t]['reason']=='published'}
    result=[]
    for x in submitted:
        k=round(float(x['epoch'])*1e6);hits=[by[n] for n in (k-1,k,k+1) if n in by]
        assert len(hits)==1;result.append(hits[0])
    assert len(set(result))==len(result)
    return set(result)
def run(root,official,out):
    prev=read(official/'B2-report.json');pair=read(official/'paired-report.json');assert prev['evaluation_integrity_pass'] and pair['passed']
    assert not prev['query_pose_fit'] and not prev['gnss_runtime'] and not prev['promotion']
    fixed=source.fetch('fixed',root)
    paths={k:root/k/'arm' for k in ('H','M-live-1',*POLICIES)}
    original={k:read(paths[k]/'B1-report.json') for k in ('H','M-live-1')}
    assert all(original[k]==pair['arm_reports'][k] for k in original)
    reports={k:read(paths[k]/'C2-report.json') for k in POLICIES}
    for k,r in reports.items():
        assert r['passed'] and r['candidate_policy']==k and r['matcher_only_change'] and not r['promotion']
        assert r['sensor_CDR']==original['M-live-1']['sensor_CDR'] and r['scan_CDR']==original['M-live-1']['scan_CDR']
        assert r['anchor_CDR']==original['M-live-1']['anchor_CDR'] and r['core_sha256']==original['M-live-1']['core_sha256']
        assert r['normalized_adapter']==original['M-live-1']['normalized_adapter']
        assert r['actual_graph_factors']['LioAbsolute']==5864 and r['actual_graph_factors']['GNSS_fixed']==0
    ref=read(ROOT/'v2/map/c0b3c-reference-result.json');req=read(ROOT/'v2/map/a2c0b3c-reference-request.json')
    b1=read(U/'map1c2b/B1_CI_REPORT.json');old=read(U/'map1c3c/C3_C_LOCAL_REPORT.json')
    assert ref['reference_inputs_verified'] and ref['reference_preflight_pass'] and not ref['query_pose_fit']
    assert ref['map_sha256']==b1['map_sha256']==source.LOCK['map_sha256'] and ref['official_revision']==source.LOCK['official']['revision']
    assert set(ref['map_fit_control_ids']).isdisjoint(ref['map_validation_control_ids']) and b1['reference_free_geometry_gate_pass'] and not b1['query_truth_read']
    for i in (1,2):assert ref[f'seq{i}_csv_sha256']==source.LOCK['official']['sha256'][f'construction_seq{i}']
    UTM=c.se3(ref['map_gravity_aligned_T_utm_map']);O=c.se3(b1['T_map_recorded_lio'])
    assert np.array_equal(UTM,np.array(old['T_utm_map'])) and np.array_equal(O,np.array(old['T_map_recorded_lio']))
    W=c.se3(original['M-live-1']['T_map_world'])
    assert all(np.max(abs(c.se3(r['T_map_world'])-W))<1e-5 for r in reports.values())
    assert np.max(abs(UTM@W-np.array(prev['T_utm_by_arm']['M-live-1'])))<1e-8
    transforms={k:UTM@c.se3(r['T_map_world']) for k,r in reports.items()}
    lever=np.array(req['base_center_in_imu_m']);assert np.array_equal(lever,c.BASE)
    source.ck(fixed/'sensor/local.txt',source.LOCK['local_sha256'])
    lio=p.load_tape(fixed/'sensor/local.txt',True);assert len(lio[0])==5867
    trajectories={k:p.load_tape(o/'run/hf_local.tum') for k,o in paths.items()}
    for k in paths:c.tape_assert_lio(paths[k]/'run/lio_local.tum',lio)
    plan=read(U/'map1c3b3/LOCAL_PLAN.json');cut=plan['approval_ns']
    gauge={k:c.gauge(trajectories['H'],trajectories[k],cut) for k in POLICIES}
    pairing={k:{b:paired(trajectories[k],trajectories[b],cut) for b in ('H','M-live-1')} for k in POLICIES}
    lock=read(H/'NOMINAL_LOCK.json')
    assert c.receipt.sha(root/'c1-normal'/'rows.json')==lock['c1_normal_rows_sha256']
    assert c.receipt.sha(root/'prior-stress'/'rows.json')==lock['source_stress_rows_sha256']
    expect={x['source_ns']:x for x in lock['per_source_expected']};assert len(expect)==562
    roster={}
    for k in paths:
        if k=='H':continue
        a=[json.loads(l) for l in (paths[k]/'run/producer.jsonl').open()]
        assert len(a)==562 and set(x['source_ns'] for x in a)==set(expect)
        roster[k]={x['source_ns']:x for x in a}
    baseline=roster['M-live-1'];assert sum(x['reason']=='published' for x in baseline.values())==265
    diagnostic={}
    for k in POLICIES:
        r=roster[k];pub={t for t,x in r.items() if x['reason']=='published'}
        graph=graph_epochs(paths[k],r);assert len(graph)==reports[k]['actual_graph_factors']['MapAbsolute']
        common=set(t for t in pub if baseline[t]['reason']=='published');assert common
        dp=[np.linalg.norm(np.array(r[t]['position_m'])-baseline[t]['position_m']) for t in sorted(common)]
        dr=[np.degrees((Rotation.from_matrix(np.array(r[t]['T_map_imu'])[:3,:3]).inv()*Rotation.from_matrix(np.array(baseline[t]['T_map_imu'])[:3,:3])).magnitude()) for t in sorted(common)]
        deviations=[dict(source_ns=t,expected=expect[t][k],actual=x.get('geometry',{}).get('reason'),outcome=x['reason'])
            for t,x in sorted(r.items()) if x.get('geometry',{}).get('reason')!=expect[t][k]]
        diagnostic[k]=dict(published=gaps(r,pub),graph=gaps(r,graph),geometry_reasons=dict(C.Counter(x.get('geometry',{}).get('reason','not_computed') for x in r.values())),
            actual_decisions=dict(C.Counter(x['reason'] for x in r.values())),nominal_shadow_expectation=lock['candidate_coverage_counts'][k],
            geometry_decision_deviations=deviations,new_vs_k12=len(pub-common),lost_vs_k12=265-len(common),common_pose_delta_m=stats(dp),common_pose_delta_deg=stats(dr))
    # Only now open the independent survey. No candidate, covariance or
    # transform changes are permitted after this point.
    source.controls('construction_seq1',official);controls=source.controls('construction_seq2',official)
    assert len(controls)==len({r['point_id'] for r in controls})==16
    gap=prev['gap_source_only_ns'];assert gap[1]-gap[0]==461400000000
    arms=dict(prev['arms'])
    for k in POLICIES:
        t,v=trajectories[k];T=transforms[k];rows=[]
        for x in controls:
            q=p.ns(x['timestamp']);assert q>cut
            pos,R,lo,hi=p.interp(t,v,q);pred=c.point(T,pos,R,lever)
            truth=np.array([float(x[n]) for n in ('easting','northing','height')])
            rows.append(dict(id=x['point_id'],env=x['env'],timestamp_ns=int(q),before_ns=lo,after_ns=hi,
                not_in_map_fit=x['point_id'] not in ref['map_fit_control_ids'],source_gnss_gap=gap[0]<q<gap[1],
                prediction_utm_m=pred.tolist(),residual_utm_m=(pred-truth).tolist()))
        groups={'all':rows,'indoor':[r for r in rows if r['env']=='indoor'],'transition':[r for r in rows if r['env']=='transition'],
            'outdoor':[r for r in rows if r['env']=='outdoor'],'not_in_map_fit':[r for r in rows if r['not_in_map_fit']],
            'source_gnss_gap':[r for r in rows if r['source_gnss_gap']]}
        assert list(map(len,groups.values()))==[16,11,2,3,9,13]
        assert [x['id'] for x in rows]==[x['id'] for x in arms['LIO']['controls']]
        arms[k]=dict(samples=len(t),groups={key:c.metric(v) for key,v in groups.items()},controls=rows)
    compare={}
    for k in POLICIES:
        compare[k]={b:{grp:{v:arms[b]['groups'][grp][v]-arms[k]['groups'][grp][v] for v in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')}
            for grp in arms[k]['groups']} for b in ('LIO','H','M-recorded','M-live-1')}
        print(k,diagnostic[k]['published'],diagnostic[k]['graph'],'all',arms[k]['groups']['all'],'gap',arms[k]['groups']['source_gnss_gap'],flush=True)
    out.parent.mkdir(parents=True,exist_ok=True);c.receipt.write(out,dict(stage='Map-2-C2-A-R1/C',evaluation_integrity_pass=True,
        prior_run=52507907678,source_run=52500694524,arm_reports=reports,geometry_graph_coverage=diagnostic,
        fixed_gauge_pairing=pairing,pre_anchor_gauge=gauge,raw_HF_steps_m={k:stats(np.linalg.norm(np.diff(v[1][:,:3],axis=0),axis=1)) for k,v in trajectories.items()},arms=arms,baseline_minus_candidate_m=compare,
        source_gnss_gap_ns=gap,reference='same frozen 16 sparse checkpoints, 9 IDs not in map fit',
        query_pose_fit=False,gnss_runtime=False,formal_accuracy_admission=False,promotion=False))
if __name__=='__main__':
    assert len(sys.argv)==5 and sys.argv[4] in POLICIES
    POLICIES=(sys.argv[4],)
    run(*map(Path,sys.argv[1:4]))
