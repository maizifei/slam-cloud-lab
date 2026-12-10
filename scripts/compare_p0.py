#!/usr/bin/env python3
"""Predeclared screening and held-rate regression; never promotes project defaults."""
import json,sys
from pathlib import Path
import numpy as np
root=Path(sys.argv[1]);mode=sys.argv[2]
variants=('tilt_walk','rigid_walk','single_alignment','time_gate')
def read(name):
    d=root/name
    try:
        m=json.loads((d/'metrics.json').read_text());g=json.loads((d/'diagnostics.json').read_text())
        if (d/'status.txt').read_text().strip()!='pass':return None
        return dict(absolute=m['rmse_3d'],aligned=m['rmse_3d_rel'],matched=m['matched'],
                    outdoor=g['groups']['outdoor']['rms'],indoor=g['groups']['indoor']['rms'],
                    transition=g['groups']['transition']['rms'],jump=g['continuity']['world']['max_m'],
                    odom_jump=g['continuity']['odom']['max_m'],duration=g['global_duration_s'],
                    lio=g['lio_samples'],global_count=g['global_samples'],
                    rejects=sum(v['association_rejected']+v['buffer_rejected'] for v in g['factors'].values()),
                    residual=g['alignment']['residual_3d_m']['nonfixed']['rms'],
                    tilt=g['alignment']['tilt_change_deg']['nonfixed']['p95'],
                    rot_z=g['alignment']['abs_rotation_z_change_m']['nonfixed']['rms'],
                    trans_z=g['alignment']['abs_translation_z_change_m']['nonfixed']['rms'])
    except (OSError,KeyError,ValueError):return None
def gates(x,refs):
    r=lambda k:float(np.mean([b[k] for b in refs]))
    return {'all_checkpoints':x['matched']==16,
            'lio_coverage':x['lio']>=min(b['lio'] for b in refs),
            'global_time_coverage':x['duration']>=.99*min(b['duration'] for b in refs),
            'global_count':x['global_count']>=.98*min(b['global_count'] for b in refs),
            'absolute_improves_10pct':x['absolute']<=.9*r('absolute'),
            'aligned_improves_10pct':x['aligned']<=.9*r('aligned'),
            'indoor_improves':x['indoor']<r('indoor'),
            'outdoor_within_5cm':x['outdoor']<=.05,
            'jump_not_worse':x['jump']<=max(b['jump'] for b in refs)+.05,
            'rejections_not_worse':x['rejects']<=max(b['rejects'] for b in refs)}
if mode=='screen':
    refs=[read('baseline_rate8'),read('baseline_repeat_rate8')]
    assert all(refs),'missing repeated 8x baseline'
    screen={};eligible=[]
    for v in variants:
        x=read(v+'_rate8')
        if x is None:screen[v]={'status':'failed'};continue
        checks=gates(x,refs);screen[v]={'metrics':x,'gates':checks,'eligible':all(checks.values())}
        if all(checks.values()):eligible.append((x['absolute'],x['aligned'],v))
    selected=min(eligible)[2] if eligible else None
    (root/'screening.json').write_text(json.dumps({'baseline':refs,'candidates':screen,'selected_for_regression':selected},indent=2))
    print(selected or 'none')
elif mode=='report':
    s=json.loads((root/'screening.json').read_text());v=s['selected_for_regression']
    all_runs={d.name:read(d.name) for d in sorted(root.iterdir()) if d.is_dir()}
    reg={}
    for rate in (1,3):
        if not v:break
        b=read(f'baseline_rate{rate}');x=read(f'{v}_rate{rate}')
        reg[str(rate)]={'baseline':b,'candidate':x,'gates':gates(x,[b]) if x and b else {'missing_run':False}}
    def cross(prefix):
        try:
            b=np.loadtxt(root/(prefix+'_rate1')/'traj_online.txt')
            out={}
            for rate in (3,8):
                a=np.loadtxt(root/(prefix+f'_rate{rate}')/'traj_online.txt')
                t=b[:,0];keep=(t>=a[0,0])&(t<=a[-1,0])
                e=np.linalg.norm(np.column_stack([np.interp(t[keep],a[:,0],a[:,i]) for i in (1,2,3)])-b[keep,1:4],axis=1)
                out[str(rate)]={'rmse_m':float(np.sqrt(np.mean(e*e))),'max_m':float(e.max())}
            return out
        except (OSError,ValueError):return None
    baseline_cross=cross('baseline');candidate_cross=cross(v) if v else None
    cross_ok=bool(baseline_cross and candidate_cross and all(candidate_cross[r]['rmse_m']<=baseline_cross[r]['rmse_m']+.02 for r in ('3','8')))
    result={'screening':s,'runs':all_runs,'regression':reg,'baseline_cross_rate':baseline_cross,'candidate_cross_rate':candidate_cross,
            'cross_rate_not_worse':cross_ok,'eligible_for_human_review':bool(v and reg and all(all(x['gates'].values()) for x in reg.values()) and cross_ok),
            'default_config_changed':False}
    (root/'comparison.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
else:raise ValueError(mode)
