"""Compare GNSS-only conditional reference computation with prior successful run.
This does not certify the physical reference frame or replace independent truth.
"""
import json,sys
from pathlib import Path
import numpy as np
old,new,out=map(Path,sys.argv[1:])
a=json.loads(old.read_text());b=json.loads(new.read_text())
x,y=[d['candidate_ranking'][0] for d in (a,b)]
checks={
    'same_selected_hypothesis':all(x[k]==y[k] for k in ('axis','point','quaternion')) and (y['axis'],y['point'],y['quaternion'])==('ENU','antenna','none'),
    'same_origin':bool(np.allclose(a['gnss_origin'],b['gnss_origin'],atol=1e-8,rtol=0)),
    'same_reference_rows':a['reference_rows']==b['reference_rows'],
    'same_calibration_count':a['rtk_cal_n']==b['rtk_cal_n'],
    'same_holdout_count':a['rtk_holdout_n']==b['rtk_holdout_n'],
    'same_shift':bool(np.allclose(x['shift'],y['shift'],atol=1e-7,rtol=0)),
    'same_holdout_rmse':abs(x['holdout']['rmse_3d']-y['holdout']['rmse_3d'])<=1e-7,
}
d=dict(checks=checks,all_pass=all(checks.values()),limitation='Conditional reference consistency only; not certified independent truth.')
out.write_text(json.dumps(d,indent=2));print(json.dumps(d,indent=2))
assert d['all_pass']
