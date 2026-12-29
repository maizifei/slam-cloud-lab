"""Independent original scorer, plus frozen equal-budget balanced-26 comparator."""
import json,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map3c'))
from score import run as score,read
def run(arm,baseline,restore,official,control,out):
    score('normal-retention',arm,baseline,restore,official,out)
    q=read(out/'report.json');b=read(control/'report.json');a=read(out/'sparse-score.json');c=read(control/'sparse-score.json')
    assert b['stage']=='Map-3-E2' and b['case']=='balanced-26' and b['evaluation_integrity_pass']
    assert q['design']['retained_points']==b['design']['retained_points']==108106
    assert q['design']['inventory']==b['design']['inventory']
    assert [x['id'] for x in a['controls']]==[x['id'] for x in c['controls']]
    metrics=('horizontal_rmse_m','vertical_rmse_m','xyz_rmse_m')
    q['same_point_budget_control']=dict(case=b['case'],actual_graph_factors=b['actual_graph_factors'],gap_map_factors=b['gap_map_factors'],
        sparse_groups=b['sparse_groups'],spatial_diagnostic=b['spatial_diagnostic'],candidate_minus_control_m={k:{m:q['sparse_groups'][k][m]-b['sparse_groups'][k][m] for m in metrics} for k in q['sparse_groups']})
    (out/'report.json').write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
    print(json.dumps(q,indent=2))
if __name__=='__main__':run(*map(Path,sys.argv[1:]))
