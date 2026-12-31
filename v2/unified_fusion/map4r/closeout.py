"""Verify Q receipts, including negative gates, without changing the frozen backend."""
import json,sys
from pathlib import Path
def read(p):return json.loads(p.read_text())
def main(pair,nominal,imu,d04,prior,out):
    p,n,i,d,c=[read(x/'report.json') for x in (pair,nominal,imu,d04,prior)]
    assert p['controlled_blackout_recovery_gate'] and not p['adaptive_diagnostic_gate'] and p['identical_sensor_CDR_and_binding']
    A=p['arms']
    for k,attempt,factors in [('full-rate',727,620),('blackout',697,594),('adaptive',677,580)]:
        a=A[k];q=a['pair']
        assert a['attempts']==attempt and a['actual_map_factors']==factors and a['strict_gate']
        assert q['H_lio_buffered']==q['M_lio_buffered']==8212 and q['GNSS_factors']==0 and not q['M_rejected']
        assert a['deadline']==0 and a['admission_fraction']==1
    assert A['blackout']['schedule']['graph_factors_inside']==0 and A['blackout']['schedule']['graph_factors_after']==579
    assert A['adaptive']['graph_outage_s']>6 and A['full-rate']['graph_outage_s']<6
    g=d['groups'];assert g['healthy_synthetic']['unique_and_reference_qualified']==2
    assert g['natural_loss']['count']==19 and g['natural_loss']['reference_qualified']==12 and g['natural_loss']['unique_and_reference_qualified']==0
    assert i['input_count']==164451 and i['no_independent_physical_calibration']
    assert n['common_epochs']==727 and n['reference_frame_crs_calibration_unqualified']
    assert c['diagnostic_live_coverage_gate_pass']
    for r in (p,n,i,d,c):assert not r['formal_accuracy'] and not r['promotion']
    out.mkdir(parents=True,exist_ok=True);(out/'report.json').write_text(json.dumps(dict(stage='Map-4R-Q-closeout',controlled_blackout_reentry=True,adaptive_gate=False,selected_diagnostic_policy='full-rate',natural_D04_recovery_qualified=False,GNSS_enabled=False,physical_calibration_qualified=False,reference_frame_qualified=False,prior_P_gate=True,formal_accuracy=False,promotion=False,actual_schedule_receipt=p),indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
