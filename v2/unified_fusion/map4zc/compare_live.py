"""Score actual in-process ROS feedback trials against locked Map-4Z-B."""
import sys,json
from pathlib import Path
def r(p):return json.loads(p.read_text())
def main(out,case,reference):
    s=r(out/'report.json');o=r(reference/'report.json');a=r(case/'report.json');l=r(case/'live-report.json')
    assert s['common_ids']==o['common_ids'] and len(s['common_ids'])==18 and s['largest_fixed_gap_ns']==o['largest_fixed_gap_ns'] and s['actual_joint_same_gnss_epochs']
    m=s['runtime_observation_metrics']['J050-dense'];assert m['map_input_count']==l['published'] and m['map_actual_factors']==a['map_count']
    assert a['actual_live_ros'] and a['feedback_proof']['verified_live_HF_seeds']==l['hf_feedback_attempts']
    def v(x):return {k:x[k]['xyz_rmse_m'] for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    result=dict(stage='Map-4Z-C-live-ROS-score',policy=l['policy'],seed_mode=l['seed_mode'],score_m=v(s['scores']['J050-dense']),prior_ZB_same_policy_score_m=v(o['scores']['J050-dense']),G_anchor_s4=v(s['scores']['G-anchor']),control_ids=s['common_ids'],attempted=l['attempts'],published=l['published'],map_factors=a['map_count'],map_factors_gap=m['map_actual_inside_fixed_gap'],counts=l['counts'],actual_HF_feedback=l['actual_HF_feedback'],feedback_proof=a['feedback_proof'],source_to_publish_proxy_p95_ms=l['source_to_publish_proxy_p95_ms'],matcher_wall_total_s=l['matcher_wall_total_s'],recovery_step_m=m['max_world_step_first5s_after_gap_m'],max_output_gap_s=m['max_output_gap_s'],formal_accuracy=False,promotion=False)
    (out/'live-comparison.json').write_text(json.dumps(result,indent=2)+'\n');print(result,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
