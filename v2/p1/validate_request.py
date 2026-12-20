"""V2-04-A is a frozen compatibility recipe, not an arbitrary P0 candidate."""
import json
from pathlib import Path
p=Path(__file__).with_name('request.json')
d=json.loads(p.read_text())
assert d['experiment_id']=='V2-P1-04-A' and d['arms']==['legacy','shared'] and d['promotion'] is False
actual=[tuple(r[k] for k in ('dataset','sequence','snapshot','variant','rate','gnss_hz','profile')) for r in d['replays']]
expected=[
 ('rtk-slam','construction_seq1','042ed37914c387ba1b189786db3a2f1afbf44b94','e2c_default',1,10,'native_10hz'),
 ('msn-de','06_1128_outdoor_campus','042ed37914c387ba1b189786db3a2f1afbf44b94','e2c_default',1,1,'msn_1hz_legacy'),
 ('i2nav-robot','building00','b2e3378c238f8ba184e7be587a6ad7fe7a1e216f','recovery',2,1,'i2nav_1hz_legacy')]
assert actual==expected
assert d['compatibility_limits']==dict(min_gate_epoch_jaccard=.98,min_decision_agreement=.98,min_submitted_epoch_jaccard=.98,min_trajectory_overlap=.95,max_sigma_relative_p95=.05,max_global_delta_rms_m=.5,max_global_delta_p95_m=1.,max_global_delta_peak_m=2.)
print('V2-P1-04-A fixed request validated')
