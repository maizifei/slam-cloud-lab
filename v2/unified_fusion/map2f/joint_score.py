"""Evaluator-only Map-3-A, same fixed map/ENU survey bridge and sparse controls."""
import json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent;ROOT=U.parents[1]
sys.path.insert(0,str(U/'map1c3c'))
import evaluate as c
sys.path.insert(0,str(U/'map2c'))
from recover import paired,stats
p=c.previous;source=c.source;read=c.read
def run(arm,restore,official,out):
    r=read(arm/'JOINT-report.json');assert r['passed'] and r['online_map_matcher'] and not r['query_truth_read'] and not r['promotion']
    assert r['actual_graph_factors']['LioAbsolute']==5864 and r['actual_graph_factors']['GNSS_fixed']>=.98*1117
    old=read(U/'map1c3c/C3_C_LOCAL_REPORT.json');ref=read(ROOT/'v2/map/c0b3c-reference-result.json');req=read(ROOT/'v2/map/a2c0b3c-reference-request.json')
    b2=read(official/'B2-report.json');assert old['evaluation_integrity_pass'] and b2['evaluation_integrity_pass'] and not old['query_pose_fit'] and not b2['query_pose_fit']
    A=c.se3(r['T_map_world']);E=c.se3(r['T_fixed_enu_world']);UTM=c.se3(ref['map_gravity_aligned_T_utm_map']);EN=c.se3(old['T_fixed_enu_map'])
    assert np.array_equal(UTM,np.array(old['T_utm_map'])) and np.max(abs(EN@A-E))<1e-8
    assert ref['map_sha256']==source.LOCK['map_sha256'] and ref['official_revision']==source.LOCK['official']['revision']
    assert set(ref['map_fit_control_ids']).isdisjoint(ref['map_validation_control_ids'])
    for i in (1,2):assert ref[f'seq{i}_csv_sha256']==source.LOCK['official']['sha256'][f'construction_seq{i}']
    lever=np.array(req['base_center_in_imu_m']);assert np.array_equal(lever,c.BASE)
    fixed=source.fetch('fixed',restore);source.ck(fixed/'sensor/local.txt',source.LOCK['local_sha256'])
    lio=p.load_tape(fixed/'sensor/local.txt',True);c.tape_assert_lio(arm/'run/lio_local.tum',lio)
    h=p.load_tape(restore/'H/arm/run/hf_local.tum');tr=p.load_tape(arm/'run/hf_local.tum')
    plan=read(U/'map1c3b3/LOCAL_PLAN.json');cut=plan['approval_ns'];gauge=c.gauge(h,tr,cut)
    pair=paired(tr,h,cut);T=UTM@A
    exp=c.validate_export(arm/'fixed_enu_base.tum',tr,E,arm/'run/traj_online.txt')
    # Survey read only after all receipts, fixed transformations and timestamps checked.
    source.controls('construction_seq1',official);controls=source.controls('construction_seq2',official)
    assert len(controls)==16==len({x['point_id'] for x in controls})
    gap=b2['gap_source_only_ns'];assert gap==old['gap_source_only_ns'] and gap[1]-gap[0]==461400000000
    rows=[]
    for x in controls:
        q=p.ns(x['timestamp']);assert q>cut
        pos,R,lo,hi=p.interp(*tr,q);pred=c.point(T,pos,R,lever)
        truth=np.array([float(x[n]) for n in ('easting','northing','height')])
        rows.append(dict(id=x['point_id'],env=x['env'],timestamp_ns=int(q),before_ns=lo,after_ns=hi,not_in_map_fit=x['point_id'] not in ref['map_fit_control_ids'],
            source_gnss_gap=gap[0]<q<gap[1],prediction_utm_m=pred.tolist(),residual_utm_m=(pred-truth).tolist()))
    groups={'all':rows,'indoor':[x for x in rows if x['env']=='indoor'],'transition':[x for x in rows if x['env']=='transition'],
        'outdoor':[x for x in rows if x['env']=='outdoor'],'not_in_map_fit':[x for x in rows if x['not_in_map_fit']],'source_gnss_gap':[x for x in rows if x['source_gnss_gap']]}
    assert list(map(len,groups.values()))==[16,11,2,3,9,13]
    g={k:c.metric(v) for k,v in groups.items()}
    controls_old={k:old['arms'][k] for k in ('G-native','G-anchor','J050')};controls_old.update({k:b2['arms'][k] for k in ('LIO','H','M-recorded','M-live-1')})
    for k,v in controls_old.items():assert [x['id'] for x in v['controls']]==[x['id'] for x in rows]
    comparison={k:{group:{v:arm0['groups'][group][v]-g[group][v] for v in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')} for group in g} for k,arm0 in controls_old.items()}
    out.parent.mkdir(parents=True,exist_ok=True);c.receipt.write(out,dict(stage='Map-3-A-score',evaluation_integrity_pass=True,policy=r['policy'],
       actual_graph_factors=r['actual_graph_factors'],groups=g,controls=rows,baseline_minus_candidate_m=comparison,baseline_groups={k:v['groups'] for k,v in controls_old.items()},
       pre_anchor_gauge=gauge,paired_vs_h=pair,actual_export_reproduction=exp,T_utm_world=T.tolist(),same_frozen_16_sparse_checkpoints=True,
       no_query_fit=True,continuous_truth=False,formal_accuracy_admission=False,promotion=False))
    print(r['policy'],json.dumps(g,indent=2),flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
