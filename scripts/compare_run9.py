#!/usr/bin/env python3
"""Predeclared screen on Seq2; transfer unchanged, no tuning on Stadtgarten."""
import json, sys
from pathlib import Path
p=Path(sys.argv[1]); mode=sys.argv[2]
variants=('tilt_walk','single_alignment_time_gate','hold','tilt_hold','tilt_hold_time_gate')

def read(name):
    d=p/name
    try:
        if (d/'status.txt').read_text().strip()!='pass': return None
        return json.loads((d/'run9_metrics.json').read_text())
    except (OSError,ValueError): return None

def gates(x,b):
    if not x or not all(b): return {'complete':False}
    def avg(f): return sum(f(t) for t in b)/len(b)
    def maxv(f): return max(f(t) for t in b)
    a=x['all']; fixed=x['by_rtk_quality']['fixed']; nf=x['by_rtk_quality']['nonfixed']
    g={
      'checkpoint_coverage':a['n']==x['total_checkpoints'] and all(a['ids']==t['all']['ids'] for t in b),
      'same_lio':all(x['lio_sha256']==t['lio_sha256'] for t in b),
      'sample_coverage':x['lio_samples']>=.99*min(t['lio_samples'] for t in b) and x['global_duration_s']>=.99*min(t['global_duration_s'] for t in b),
      'absolute_3d_gain_5pct':a['rmse_3d']<=.95*avg(lambda t:t['all']['rmse_3d']),
      'absolute_z_gain_5pct':a['rmse_z']<=.95*avg(lambda t:t['all']['rmse_z']),
      'world_step':x['world_step']['max_m']<=maxv(lambda t:t['world_step']['max_m'])+.05,
      'odom_step':x['odom_step']['max_m']<=maxv(lambda t:t['odom_step']['max_m'])+.05,
      'world_to_odom_step':x['world_to_odom_step']['max_m']<=maxv(lambda t:t['world_to_odom_step']['max_m'])+.05}
    if x.get('expected_lio_scans'):
        g['input_scan_coverage']=all(t['lio_samples']>=.98*t['expected_lio_scans'] for t in [x,*b])
    if fixed['n'] and all(fixed['ids']==t['by_rtk_quality']['fixed']['ids'] for t in b):
        g['fixed_3d_not_worse']=fixed['rmse_3d']<=avg(lambda t:t['by_rtk_quality']['fixed']['rmse_3d'])+.02
    elif fixed['n'] or any(t['by_rtk_quality']['fixed']['n'] for t in b): g['fixed_coverage']=False
    if nf['n'] and all(nf['ids']==t['by_rtk_quality']['nonfixed']['ids'] for t in b):
        g['nonfixed_z_not_worse']=nf['rmse_z']<=avg(lambda t:t['by_rtk_quality']['nonfixed']['rmse_z'])+.02
    elif nf['n'] or any(t['by_rtk_quality']['nonfixed']['n'] for t in b): g['nonfixed_coverage']=False
    # Raw 2s post-recovery correction continuity; compare only windows observed in all cases.
    for i,gap in enumerate(x['gaps_min_5s']):
        if not gap['recovered']: continue
        v=gap['recovery_2s']['world_to_odom']['max_m']
        refs=[t['gaps_min_5s'][i]['recovery_2s']['world_to_odom']['max_m'] for t in b]
        if v is not None and all(r is not None for r in refs):
            g[f'gap_{i+1}_recovery_step']=v<=max(refs)+.05
        elif v is not None or any(r is not None for r in refs):
            g[f'gap_{i+1}_recovery_coverage']=False
    return g

def dump(name,obj):
    (p/name).write_text(json.dumps(obj,indent=2,allow_nan=False))

def brief(x):
    if not x:return None
    return {k:x[k] for k in ('all','by_rtk_quality','aligned_rmse_3d','lio_samples','global_duration_s','world_step','odom_step','world_to_odom_step','factors','lio_sha256')}

if mode=='screen':
    b=[read('baseline_rate8'),read('baseline_repeat_rate8')]
    xs={v:read(v+'_rate8') for v in variants}
    checks={v:gates(x,b) for v,x in xs.items()}
    eligible=sorted((x['all']['rmse_z'],x['all']['rmse_3d'],v) for v,x in xs.items() if all(checks[v].values()))
    selected=eligible[0][2] if eligible else None
    dump('screening.json',{'baseline':[brief(t) for t in b],'candidates':{v:{'metrics':brief(xs[v]),'gates':checks[v]} for v in variants},'selected':selected})
    print(selected or 'none')
elif mode=='report':
    v=sys.argv[3]; cases={d.name:read(d.name) for d in p.iterdir() if d.is_dir()}
    screening=json.loads((p/'screening.json').read_text())
    g=gates(cases.get(v+'_rate1'),[cases.get('baseline_rate1')])
    dump('comparison.json',{'screening':screening,'transferred_candidate':v,'runs':{k:brief(x) for k,x in cases.items()},'rate1_gates':g,'rate1_pass':all(g.values()),'default_config_changed':False})
    print(json.dumps({'transferred_candidate':v,'rate1_gates':g,'rate1_pass':all(g.values())},indent=2))
else:raise ValueError(mode)
