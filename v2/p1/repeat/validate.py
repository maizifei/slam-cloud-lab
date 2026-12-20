#!/usr/bin/env python3
"""This staged experiment is a fixed executable request, not arbitrary dispatch."""
import json
from pathlib import Path
def request(path):
    p=Path(path);r=json.loads(p.read_text())
    assert r['experiment_id']=='V2-P1-05-A' and r['promotion'] is False
    keys=('dataset','sequence','snapshot','variant','rate','gnss_hz','profile','legacy_repeats')
    assert [tuple(x[k] for k in keys) for x in r['replays']]==[
        ('msn-de','07_1128_outdoor_campus','042ed37914c387ba1b189786db3a2f1afbf44b94','e2c_default',1,1,'msn_1hz_legacy',3),
        ('i2nav-robot','building00','b2e3378c238f8ba184e7be587a6ad7fe7a1e216f','recovery',1,1,'i2nav_1hz_legacy',2)]
    assert r['compatibility_limits']==dict(min_gate_epoch_jaccard=.98,min_decision_agreement=.98,min_submitted_epoch_jaccard=.98,min_trajectory_overlap=.95,max_sigma_relative_p95=.05,max_global_delta_rms_m=.5,max_global_delta_p95_m=1.,max_global_delta_peak_m=2.)
    return r
if __name__=='__main__':
    request(Path(__file__).with_name('request.json'));print('V2-P1-05-A frozen case matrix validated')
