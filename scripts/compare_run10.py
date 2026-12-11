#!/usr/bin/env python3
"""Compare to B4, with fixed predeclared gates. Never promote on a green workflow alone."""
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
variants=('tilt_hold','tilt_hold_innovation','tilt_hold_recovery')
def read(name):
    d=p/name
    if not (d/'status.txt').exists() or (d/'status.txt').read_text().strip()!='pass':return None
    return json.loads((d/'run10_metrics.json').read_text())
def gate(x,refs):
    if not x or not all(refs):return {'complete':False}
    avg=lambda f:sum(f(r) for r in refs)/len(refs)
    mx=lambda f:max(f(r) for r in refs)
    get=lambda k:lambda r:r['all'][k]
    corr=lambda r:r['correction']['position_m']['max']
    rot=lambda r:r['correction']['rotation_deg']['max']
    # Noninferiority on accuracy, improvement on recovery continuity; not tuned against GT.
    g={'complete_checkpoints':x['all']['n']==x['total_checkpoints'] and all(x['all']['ids']==r['all']['ids'] for r in refs),
       'same_lio':all(x['lio_sha256']==r['lio_sha256'] for r in refs),
       'coverage':x['lio_samples']>=.98*x['expected_lio_scans'] and x['global_duration_s']>=.99*min(r['global_duration_s'] for r in refs),
       '3d_noninferior':x['all']['rmse_3d']<=avg(get('rmse_3d'))+max(.02,.05*avg(get('rmse_3d'))),
       'z_noninferior':x['all']['rmse_z']<=avg(get('rmse_z'))+max(.02,.05*avg(get('rmse_z'))),
       'correction_not_worse':corr(x)<=mx(corr)+.05,
       'rotation_not_worse':rot(x)<=mx(rot)+.5,
       'local_step_not_worse':x['odom_step']['max_m']<=mx(lambda r:r['odom_step']['max_m'])+.05,
       'gnss_factor_coverage':x['factors']['GNSS_fixed']['buffered']>=.8*avg(lambda r:r['factors']['GNSS_fixed']['buffered']),
       'quality_log_present':x['quality']['rows']>0}
    for phase,k in [('fixed','rmse_3d'),('nonfixed','rmse_z')]:
        a=x['by_rtk_quality'][phase]
        if a['n'] and all(a['ids']==r['by_rtk_quality'][phase]['ids'] for r in refs):
            g[phase+'_noninferior']=a[k]<=avg(lambda r:r['by_rtk_quality'][phase][k])+.02
        else:g[phase+'_coverage']=False
    for i,gap in enumerate(x['gaps_min_5s']):
        if not gap['recovered']:continue
        for horizon in ('rtk_return_20s','until_next_gap'):
            v=gap['recovery_quality'][horizon]['position_m']['max']
            ref=[r['gaps_min_5s'][i]['recovery_quality'][horizon]['position_m']['max'] for r in refs]
            g[f'gap_{i+1}_{horizon}']=v is not None and all(t is not None for t in ref) and v<=max(ref)+.05
    if x['sequence']=='stadtgarten_seq1':
        g['city_peak_correction_gain_20pct']=corr(x)<=.8*avg(corr)
    return g
cases={n:read(n) for n in [v+'_rate'+str(rate) for v in variants for rate in (8,1)]+['tilt_hold_repeat_rate8']}
report={'all_cases_complete':all(cases.values()),'runs':{},'gates':{},'default_config_changed':False}
for name,x in cases.items():
    report['runs'][name]=None if x is None else {k:x[k] for k in ('all','by_rtk_quality','lio_sha256','quality','correction','factors','gaps_min_5s','world_step','odom_step')}
for rate in (8,1):
    refs=[cases['tilt_hold_rate'+str(rate)]]
    if rate==8:refs.append(cases['tilt_hold_repeat_rate8'])
    report['gates'][str(rate)]={v:gate(cases[v+'_rate'+str(rate)],refs) for v in variants[1:]}
(p/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False))
print(json.dumps({'all_cases_complete':report['all_cases_complete'],'gates':report['gates']},indent=2))
assert report['all_cases_complete']
