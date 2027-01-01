"""Independently compare rematched schedules with archived scale-4 controls."""
import sys,json
from pathlib import Path
def read(p):return json.loads(p.read_text())
def main(policy,out,case,match,anchor,old_dense,old_outage):
    a=read(out/'report.json');b=read(old_dense/'report.json');c=read(old_outage/'report.json');r=read(case/'report.json');m=read(match/'report.json');g=read(anchor/'report.json')
    assert a['common_ids']==b['common_ids']==c['common_ids'] and len(a['common_ids'])==18 and a['largest_fixed_gap_ns']==b['largest_fixed_gap_ns']==c['largest_fixed_gap_ns']
    assert a['actual_joint_same_gnss_epochs'] and r['GNSS_submit_epochs_ns']==g['GNSS_submit_epochs_ns'] and r['gnss_sigma_floor_scale']==4
    assert r['rematched_schedule']==m['policy']==policy and m['feedback_only_past_delivered_match']
    q=a['runtime_observation_metrics']['J050-dense'];assert q['map_input_count']==r['map_input_count']==m['published'] and q['map_actual_factors']==r['map_count']
    assert q['map_input_inside_fixed_gap']==m['inside_longest_fixed_gap']
    def vals(x):return {k:x[k]['xyz_rmse_m'] for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    result=dict(stage='Map-4Z-B-new-causal-match-real-HF-score',policy=policy,control_ids=a['common_ids'],score_m=vals(a['scores']['J050-dense']),G_anchor_s4=vals(a['scores']['G-anchor']),prior_recorded_dense_s4=vals(b['scores']['J050-dense']),prior_recorded_outage_s4=vals(c['scores']['J050-dense']),matched_attempts=m['attempted'],match_result_counts=m['counts'],source_to_finish_p95_ms=m['p95_source_to_finish_ms'],matcher_wall_total_s=m['matcher_wall_total_s'],map_published=m['published'],map_factors=r['map_count'],map_actual_inside_gap=q['map_actual_inside_fixed_gap'],actual_GNSS_equal=True,max_output_gap_s=q['max_output_gap_s'],recovery_5s_max_step_m=q['max_world_step_first5s_after_gap_m'],new_matches_not_archived_subset=True,live_ros=False,joint_HF_feedback=False,promotion=False,formal_accuracy=False)
    (out/'rematch-comparison.json').write_text(json.dumps(result,indent=2)+'\n');print(result,flush=True)
if __name__=='__main__':main(sys.argv[1],*map(Path,sys.argv[2:]))
