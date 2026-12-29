"""Map-3-B2-R1 / Map-3-C2. Sparse survey scorer + fixed map comparator.
Reference is read only after the actual native evidence is admitted.
"""
import json,sys
from pathlib import Path
from trajectory import anchor,tape,compare
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2f'))
import joint_score as s
read=s.read
def run(mode,arm,baseline,restore,official,out):
    assert mode in ('corridor','spatial','coverage','normal-retention')
    out.mkdir(parents=True,exist_ok=True)
    jr=read(arm/'JOINT-report.json')
    assert jr['passed'] and jr['actual_graph_factors']['LioAbsolute']==5864 and jr['actual_graph_factors']['GNSS_fixed']>=.98*1117
    if mode=='corridor':
        assert jr['availability_case']=='gap-corridor-only' and jr['unavailable_scan_emissions']==0
        windows=[('map_unavailable',lo,hi) for lo,hi in jr['availability']['unavailable_windows_ns']]
        design=jr['availability']
    else:
        assert jr['stage']==({'coverage':'Map-3-E1','normal-retention':'Map-3-F4','spatial':'Map-3-C1'}[mode]) and jr['spatial_retention_verified'] and not jr['query_truth_read']
        design=jr['spatial_map'];windows=[]
    # This is the same independent frozen sparse scoring contract as Map-3-A.
    s.run(arm,restore,official,out/'sparse-score.json')
    score=read(out/'sparse-score.json')
    base=read(U/'map3b/LOCAL_REVIEW.json')['joint_scores']['K12-MS-guard']
    assert [x['id'] for x in base['controls']]==[x['id'] for x in score['controls']]
    d=baseline/'prepared/live/run';w=anchor(d/'map_prior_anchor.csv')
    a,b=tape(d/'hf_local.tum'),tape(arm/'run/hf_local.tum')
    gap=read(U/'map1c3b3/LOCAL_PLAN.json')['largest_fixed_gap']
    windows += [('source_gnss_fixed_gap',gap['previous_source_ns'],gap['source_ns'])]
    tr=compare(a,b,w,jr['T_map_world'],s.c.BASE,windows)
    keys=('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')
    delta={k:{m:score['groups'][k][m]-base['groups'][k][m] for m in keys} for k in score['groups']}
    res=dict(stage='Map-3-B2-R1' if mode=='corridor' else ({'coverage':'Map-3-E2','normal-retention':'Map-3-F5','spatial':'Map-3-C2'}[mode]),case=design['case'],evaluation_integrity_pass=True,
      design=design,actual_graph_factors=jr['actual_graph_factors'],gap_map_factors=jr['map_factors_inside_largest_fixed_gap'],
      sparse_groups=score['groups'],unmasked_guard_sparse_groups=base['groups'],candidate_minus_unmasked_sparse_m=delta,
      producer_decisions=jr['producer_decisions'],raw_step_m=jr['raw_step_m'],postgap_first_5s_step_m=jr['postgap_first_5s_step_m'],
      trajectory=tr,continuous_truth=False,formal_accuracy_admission=False,promotion=False)
    if mode in ('spatial','coverage','normal-retention'):
        res['spatial_diagnostic']=jr['spatial_diagnostic']
        if jr.get('diagnostic_only'):
            assert not jr['original_map_count_screen_pass'] and jr['actual_map_coverage_failure']
            res.update(diagnostic_only=True,original_map_count_screen_pass=False,actual_map_coverage_failure=True)
    s.c.receipt.write(out/'report.json',res);print(json.dumps(res,indent=2),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))

