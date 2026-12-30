"""Reconfirm D04 policy comparison and D07 CRS isolation from exact reports."""
import json,sys
from pathlib import Path
from h_audit import read,write
def main(adapt,black,coord,out):
    a=read(adapt/'report.json');b=read(black/'report.json');c=read(coord/'report.json')
    for x in (a,b):
        assert x['stage']=='Map-4J-live-nominal-score' and not x['formal_accuracy']
    x=a['schedule_audit'];y=b['schedule_audit']
    assert x['candidate_total']==y['candidate_total']==676 and x['attempted']==207 and a['map_factor_count']==103
    assert y['graph_factors_inside']==0 and y['controlled_reentry_observed'] and b['map_factor_count']==73
    assert not c['crs_certified'] and not c['promotion']
    result=dict(stage='Map-4K-closeout-Map-4J',D04_adaptive_attempts=x['attempted'],total_eligible=x['candidate_total'],attempt_reduction_vs_all=1-x['attempt_fraction'],
        D04_adaptive_actual_map=a['map_factor_count'],D04_blackout_actual_map=b['map_factor_count'],D04_blackout_post_window_delay_s=y['first_post_window_delay_s'],
        D04_adaptive_nominal_RMSE=a['groups']['all']['M']['position_m']['rms'],D04_blackout_nominal_RMSE=b['groups']['all']['M']['position_m']['rms'],
        D04_long_natural_outage_not_recovered=True,D07_GNSS_map_heldout_RMS=c['GNSS_to_map_reference']['heldout_SE2']['rms'],D07_GNSS_map_admission=False,
        formal_accuracy=False,promotion=False)
    write(out/'Map4J-closeout.json',result);print(result)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
