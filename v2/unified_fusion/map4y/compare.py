"""Validate no accidental changes to GNSS epochs or comparison control roster."""
import sys,json
from pathlib import Path
def r(p):return json.loads(p.read_text())
def main(case,scale,out,new,old_score,old_g,old_j):
    a=r(out/'report.json');b=r(old_score/'report.json');c=r(new/'report.json');g=r(old_g/'report.json');j=r(old_j/'report.json')
    assert a['common_ids']==b['common_ids'] and len(a['common_ids'])==18 and a['largest_fixed_gap_ns']==b['largest_fixed_gap_ns']
    assert c['GNSS_submit_epochs_ns']==g['GNSS_submit_epochs_ns']==j['GNSS_submit_epochs_ns'] and c['gnss_sigma_floor_scale']==scale
    k='G-anchor' if case=='anchor' else 'J050-dense'
    expected={'anchor':0,'dense':152,'outage':95}[case]
    assert c['map_count']==expected and a['runtime_observation_metrics'][k]['map_actual_factors']==expected
    assert c['actual_factors']['LioAbsolute']==j['actual_factors']['LioAbsolute']
    reference=g if case=='anchor' else j
    assert all(c['fingerprints'][key]==reference['fingerprints'][key] for key in c['fingerprints'] if case!='outage' or key!='/map/prior_pose')
    assert max(abs(x-scale*y) for x,y in zip(c['GNSS_sigma_world_m'],reference['GNSS_sigma_world_m']))<=1e-9
    def values(sc):return {k:sc[k]['xyz_rmse_m'] for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    summary=dict(stage='Map-4Y-controlled-weight-ablation',case=case,scale=scale,GNSS_sigma_world_m=c['GNSS_sigma_world_m'],same_GNSS_epochs=True,map_factors=expected,control_ids=a['common_ids'],score_m=values(a['scores'][k]),R2_dense_score_m=values(b['scores']['J050-dense']),R2_anchor_score_m=values(b['scores']['G-anchor']),M_dense_score_m=values(b['scores']['M-dense']),max_step_m=c['hf_max_step_m'],innovation=c['GNSS_innovation_m'],promotion=False,formal_accuracy=False)
    if case=='dense' and scale==1:
        t=a['scores'][k];u=b['scores'][k]
        summary['repeat_scale1_delta_xyz_rmse_m']={k:values(t)[k]-values(u)[k] for k in values(t)}
        assert max(abs(x) for x in summary['repeat_scale1_delta_xyz_rmse_m'].values())<=.03
    (out/'weight-comparison.json').write_text(json.dumps(summary,indent=2)+'\n');print(summary,flush=True)
if __name__=='__main__':main(sys.argv[1],int(sys.argv[2]),*map(Path,sys.argv[3:]))
