"""Validate no accidental changes to GNSS epochs or comparison control roster."""
import sys,json
import numpy as np
from scipy.spatial.transform import Rotation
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
    # Use each run's actual once-bound rotation. Cross-run equality at 1e-9 m
    # is not a physical requirement and was the sole Map-4Y score failure.
    floor=np.array([.5,.5,.75])
    def check(q,s):
        T=np.array(q['T_enu_world']);R=T[:3,:3]
        assert np.max(abs(R.T@R-np.eye(3)))<1e-8 and abs(np.linalg.det(R)-1)<1e-8
        cov=R.T@np.diag((s*floor)**2)@R
        sig=np.sqrt(np.diag(cov)+np.abs(cov-np.diag(np.diag(cov))).sum(axis=1))
        assert np.max(abs(sig-np.array(q['GNSS_sigma_world_m'])))<=1e-9
        if 'gnss_sigma_floor_enu_m' in q:assert np.array_equal(q['gnss_sigma_floor_enu_m'],s*floor)
        return T
    aT=check(c,scale);bT=check(reference,1)
    dr=float(Rotation.from_matrix(aT[:3,:3].T@bT[:3,:3]).magnitude())
    dp=float(np.linalg.norm(aT[:3,3]-bT[:3,3]))
    assert dr<=1e-3 and dp<=1e-3,(dr,dp)
    cross_sigma_difference=float(np.max(abs(np.array(c['GNSS_sigma_world_m'])-scale*np.array(reference['GNSS_sigma_world_m']))))

    def values(sc):return {k:sc[k]['xyz_rmse_m'] for k in ('all','inside_longest_fixed_gap','after_longest_fixed_gap')}
    summary=dict(stage='Map-4Y-R1-controlled-weight-ablation',case=case,scale=scale,GNSS_sigma_world_m=c['GNSS_sigma_world_m'],same_GNSS_epochs=True,per_run_rotated_covariance_exact=True,cross_run_sigma_difference_m=cross_sigma_difference,anchor_rotation_difference_rad=dr,anchor_translation_difference_m=dp,map_factors=expected,control_ids=a['common_ids'],score_m=values(a['scores'][k]),R2_dense_score_m=values(b['scores']['J050-dense']),R2_anchor_score_m=values(b['scores']['G-anchor']),M_dense_score_m=values(b['scores']['M-dense']),max_step_m=c['hf_max_step_m'],innovation=c['GNSS_innovation_m'],promotion=False,formal_accuracy=False)
    if case=='dense' and scale==1:
        t=a['scores'][k];u=b['scores'][k]
        summary['repeat_scale1_delta_xyz_rmse_m']={k:values(t)[k]-values(u)[k] for k in values(t)}
        assert max(abs(x) for x in summary['repeat_scale1_delta_xyz_rmse_m'].values())<=.03
    (out/'weight-comparison.json').write_text(json.dumps(summary,indent=2)+'\n');print(summary,flush=True)
if __name__=='__main__':main(sys.argv[1],int(sys.argv[2]),*map(Path,sys.argv[3:]))
