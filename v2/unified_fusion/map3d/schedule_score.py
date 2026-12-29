"""Independent sparse control and fixed-gauge same-geometry comparison."""
import json,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3c'))
from trajectory import anchor,tape,compare
sys.path.insert(0,str(U/'map2f'))
import joint_score as s
def run(arm,geometry,geometry_score,restore,official,out):
    out.mkdir(parents=True,exist_ok=True)
    r=s.read(arm/'JOINT-report.json');old=s.read(geometry_score/'report.json')
    assert r['stage'] in ('Map-3-D1','Map-3-F1','Map-3-G2') and r['scheduler_integrity_pass'] and r['map_model_same_as_control']
    assert r['scheduler_config']['map_case']==old['case'] and old['evaluation_integrity_pass']
    if r['stage'] in ('Map-3-F1','Map-3-G2'):
        assert old['stage']==('Map-3-F5' if r['stage']=='Map-3-G2' else 'Map-3-E2') and r['spatial_map']==old['design']
    assert r['actual_graph_factors']['GNSS_fixed']==old['actual_graph_factors']['GNSS_fixed']==1117
    assert r['actual_graph_factors']['LioAbsolute']==old['actual_graph_factors']['LioAbsolute']==5864
    s.run(arm,restore,official,out/'sparse-score.json')
    x=s.read(out/'sparse-score.json');b=s.read(geometry_score/'sparse-score.json')
    assert [v['id'] for v in x['controls']]==[v['id'] for v in b['controls']]
    ds={k:{m:x['groups'][k][m]-b['groups'][k][m] for m in ('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')} for k in x['groups']}
    d=geometry/'arm/run';p=s.read(U/'map1c3b3/LOCAL_PLAN.json')['largest_fixed_gap']
    tr=compare(tape(d/'hf_local.tum'),tape(arm/'run/hf_local.tum'),anchor(d/'map_prior_anchor.csv'),r['T_map_world'],s.c.BASE,
        [('source_gnss_fixed_gap',p['previous_source_ns'],p['source_ns'])])
    res=dict(stage='Map-3-G3' if r['stage']=='Map-3-G2' else ('Map-3-F2' if r['stage']=='Map-3-F1' else 'Map-3-D2'),case=r['scheduler_config']['case'],evaluation_integrity_pass=True,config=r['scheduler_config'],
      scheduler=r['scheduler_diagnostic'],actual_graph_factors=r['actual_graph_factors'],gap_map_factors=r['map_factors_inside_largest_fixed_gap'],
      control_graph_factors=old['actual_graph_factors'],control_gap_map_factors=old['gap_map_factors'],
      sparse_groups=x['groups'],same_geometry_control_sparse_groups=b['groups'],scheduled_minus_control_sparse_m=ds,
      trajectory=tr,raw_step_m=r['raw_step_m'],postgap_first_5s_step_m=r['postgap_first_5s_step_m'],
      continuous_truth=False,formal_accuracy_admission=False,promotion=False,gnss_factor_filtering=False)
    res.update(original_all_scan_coverage_screen_pass=r.get('original_all_scan_coverage_screen_pass',r['coverage_screen_pass']),attempted_publish_fraction=r.get('attempted_publish_fraction'),anchor_consistency=r.get('anchor_consistency'),archive_recovery=r.get('archive_recovery'));
    s.c.receipt.write(out/'report.json',res);print(json.dumps(res,indent=2),flush=True)
if __name__=='__main__':run(*map(Path,sys.argv[1:]))


