import sys
from pathlib import Path
from contracts import read,write
def main(full,light,rfull,rlight,out):
    a,b=[read(x/'sparse-score.json') for x in (full,light)]
    r,s=[read(x/'report.json') for x in (rfull,rlight)]
    assert a['baseline_groups']==b['baseline_groups']
    for x,z,count in ((a,r,547),(b,s,543)):
        assert x['evaluation_integrity_pass'] and x['same_frozen_16_sparse_checkpoints'] and x['no_query_fit'] and not x['formal_accuracy_admission'] and not x['promotion']
        assert x['actual_graph_factors']==dict(LioAbsolute=5864,GNSS_fixed=1117,MapAbsolute=count)
        assert z['all_epochs'] and z['checked']==562 and z['added']==z['lost']==0 and z['prior_dispositions']['accepted']==count
    assert [(x['id'],x['timestamp_ns']) for x in a['controls']]==[(x['id'],x['timestamp_ns']) for x in b['controls']]
    g=a['baseline_groups']
    arms={k:g[v] for k,v in [('LIO','LIO'),('H','H'),('G_native','G-native'),('G_anchor','G-anchor'),('M_live_K12','M-live-1'),('M_recorded','M-recorded')]}
    arms.update(F_full=a['groups'],F_light26=b['groups'])
    overall={k:{group:{v:x[group][v] for v in ('n','xyz_rmse_m','horizontal_rmse_m','vertical_rmse_m')} for group in ('all','source_gnss_gap')} for k,x in arms.items()}
    write(out/'report.json',dict(stage='Map-4S-Construction-paired-ablation-receipt',arms=overall,full_actual_factors=a['actual_graph_factors'],light_actual_factors=b['actual_graph_factors'],same_16_controls=True,same_13_gap_controls=True,archive_reduction_only=True,not_continuous_truth=True,not_all_arms_identical_start_protocol=True,formal_accuracy=False,promotion=False))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
