"""Evaluator-only diagnostic sparse surveyed checkpoints. No query alignment."""
import sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent;U=HERE.parent;ROOT=U.parents[1]
sys.path.insert(0,str(U/'map1c3c'))
import evaluate as c
p=c.previous;source=c.source;read=c.read
ARMS=('H','M-recorded','M-live-1','M-live-2')
def run(root,official,out):
    pair=read(root/'paired/paired-report.json')
    assert pair['passed'] and pair['same_sensor_CDR'] and pair['same_live_scan_CDR'] and pair['same_map_anchor_CDR'] and pair['no_query_truth']
    fixed=source.fetch('fixed',root);paths={k:root/k/'arm' for k in ARMS}
    reports={k:read(paths[k]/'B1-report.json') for k in ARMS}
    assert reports==pair['arm_reports'] and all(r['passed'] and not r['query_truth_read'] and not r['formal_accuracy_admission'] and not r['promotion'] for r in reports.values())
    ref=read(ROOT/'v2/map/c0b3c-reference-result.json');req=read(ROOT/'v2/map/a2c0b3c-reference-request.json')
    b1=read(U/'map1c2b/B1_CI_REPORT.json');old=read(U/'map1c3c/C3_C_LOCAL_REPORT.json')
    assert old['evaluation_integrity_pass'] and not old['formal_accuracy_admission'] and not old['promotion']
    assert ref['reference_inputs_verified'] and ref['reference_preflight_pass'] and not ref['query_pose_fit']
    assert ref['map_sha256']==b1['map_sha256']==source.LOCK['map_sha256'] and ref['official_revision']==source.LOCK['official']['revision']
    assert set(ref['map_fit_control_ids']).isdisjoint(ref['map_validation_control_ids'])
    assert b1['reference_free_geometry_gate_pass'] and not b1['query_truth_read']
    for i in (1,2):assert ref[f'seq{i}_csv_sha256']==source.LOCK['official']['sha256'][f'construction_seq{i}']
    UTM=c.se3(ref['map_gravity_aligned_T_utm_map']);O=c.se3(b1['T_map_recorded_lio'])
    assert np.array_equal(UTM,np.array(old['T_utm_map'])) and np.array_equal(O,np.array(old['T_map_recorded_lio']))
    W={k:c.se3(reports[k]['T_map_world']) for k in ARMS if k!='H'}
    assert max(np.max(abs(v-W['M-recorded'])) for v in W.values())<1e-5
    # H gets the common reference-free same-start gauge only in this evaluator.
    transforms={'LIO':UTM@O,'H':UTM@W['M-recorded'],**{k:UTM@v for k,v in W.items()}}
    lever=np.array(req['base_center_in_imu_m']);assert np.array_equal(lever,c.BASE)
    source.ck(fixed/'sensor/local.txt',source.LOCK['local_sha256'])
    lio=p.load_tape(fixed/'sensor/local.txt',True);assert len(lio[0])==5867
    trajectories={k:p.load_tape(paths[k]/'run/hf_local.tum') for k in ARMS};trajectories['LIO']=lio
    for k in ARMS:c.tape_assert_lio(paths[k]/'run/lio_local.tum',lio)
    plan=read(U/'map1c3b3/LOCAL_PLAN.json')
    gauge={k:c.gauge(trajectories['H'],trajectories[k],plan['approval_ns']) for k in W}
    g=sorted(set(int(r['source_ns']) for r in read(fixed/'gnss.json')['rows']));i=int(np.argmax(np.diff(g)));gap=(g[i],g[i+1])
    assert gap[1]-gap[0]==461400000000
    # Transforms and all source checks fixed BEFORE opening independent query survey.
    source.controls('construction_seq1',official);controls=source.controls('construction_seq2',official)
    assert len(controls)==len({r['point_id'] for r in controls})==16
    arms={}
    for arm,(t,v) in trajectories.items():
        T=transforms[arm];rows=[]
        for x in controls:
            q=p.ns(x['timestamp']);assert q>plan['approval_ns']
            pos,R,lo,hi=p.interp(t,v,q);pred=c.point(T,pos,R,lever)
            truth=np.array([float(x[k]) for k in ('easting','northing','height')])
            rows.append(dict(id=x['point_id'],env=x['env'],timestamp_ns=int(q),before_ns=lo,after_ns=hi,
                not_in_map_fit=x['point_id'] not in ref['map_fit_control_ids'],source_gnss_gap=gap[0]<q<gap[1],
                prediction_utm_m=pred.tolist(),residual_utm_m=(pred-truth).tolist()))
        groups={'all':rows,'indoor':[r for r in rows if r['env']=='indoor'],'transition':[r for r in rows if r['env']=='transition'],
            'outdoor':[r for r in rows if r['env']=='outdoor'],'not_in_map_fit':[r for r in rows if r['not_in_map_fit']],
            'source_gnss_gap':[r for r in rows if r['source_gnss_gap']]}
        assert list(map(len,groups.values()))==[16,11,2,3,9,13]
        arms[arm]=dict(samples=len(t),max_bracket_endpoint_ms=max(max(r['before_ns'],r['after_ns']) for r in rows)/1e6,
            groups={k:c.metric(v) for k,v in groups.items()},controls=rows)
    for k in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m'):
        assert abs(arms['LIO']['groups']['all'][k]-old['arms']['LIO']['groups']['all'][k])<1e-7
    paired={}
    for x in ('M-live-1','M-live-2'):
        for y in ('LIO','H','M-recorded'):
            paired[x+'__vs__'+y]={g:{k:dict(candidate=arms[x]['groups'][g][k],baseline=arms[y]['groups'][g][k],
                  baseline_minus_candidate=arms[y]['groups'][g][k]-arms[x]['groups'][g][k])
                  for k in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')} for g in arms[x]['groups']}
    report=dict(stage='Map-2-B2',evaluation_integrity_pass=True,source_stage='Map-2-B1',reference='16 independent sparse surveyed base-center checkpoints (not continuous trajectory truth)',
        reference_calibration=ref['map_validation'],official_revision=source.LOCK['official']['revision'],base_center_in_imu_m=lever.tolist(),
        T_utm_by_arm={k:v.tolist() for k,v in transforms.items()},pre_anchor_gauge=gauge,gap_source_only_ns=list(gap),arms=arms,paired_online_vs_controls=paired,
        live_coverage_screen_pass_all=pair['live_coverage_screen_pass_all'],query_pose_fit=False,gnss_runtime=False,formal_accuracy_admission=False,promotion=False)
    out.parent.mkdir(parents=True,exist_ok=True);c.receipt.write(out,report)
    for k,a in arms.items():print(k,'all',a['groups']['all'],'gap',a['groups']['source_gnss_gap'])
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
