"""Compare a new J subset to the exact R2 common controls and actual map receipts."""
import sys,json
from pathlib import Path
def read(p):return json.loads(p.read_text())
def run(policy,out,case,old):
    a=read(out/'report.json');b=read(old/'report.json');selection=read(case/'selection-report.json')
    assert a['common_ids']==b['common_ids'] and a['largest_fixed_gap_ns']==b['largest_fixed_gap_ns'] and a['actual_joint_same_gnss_epochs']
    assert selection['policy']==policy and a['runtime_observation_metrics']['J050-dense']['map_input_count']==selection['selected_map_count']
    assert a['runtime_observation_metrics']['J050-dense']['map_input_inside_fixed_gap']==selection['inside_longest_fixed_gap']
    def values(sc):return {k:sc[k]['xyz_rmse_m'] if sc[k] is not None else None for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    r=dict(stage='Map-4X-light-map-paired-score',policy=policy,same_control_ids=a['common_ids'],selected_count=selection['selected_map_count'],selected_inside_gap=selection['inside_longest_fixed_gap'],actual=a['runtime_observation_metrics']['J050-dense'],R2_dense_actual=b['runtime_observation_metrics']['J050-dense'],score_m=values(a['scores']['J050-dense']),R2_dense_score_m=values(b['scores']['J050-dense']),R2_G_anchor_score_m=values(b['scores']['G-anchor']),same_GNSS_epochs=True,recorded_observation_ablation_only=True,promotion=False)
    (out/'policy-comparison.json').write_text(json.dumps(r,indent=2)+'\n')
    print({k:v for k,v in r.items() if k not in ('actual','R2_dense_actual')},flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))
