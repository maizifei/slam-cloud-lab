#!/usr/bin/env python3
"""Run7/8 predeclared comparison; reports failures and avoids automatic promotion."""
import sys,json
from pathlib import Path
p=Path(sys.argv[1]);stage,mode=sys.argv[2:4]
def read(name):
    d=p/name
    try:
        if (d/'status.txt').read_text().strip()!='pass':return None
        m=json.loads((d/'metrics.json').read_text());g=json.loads((d/'diagnostics.json').read_text());x=json.loads((d/'next_metrics.json').read_text())
        return {'absolute':m['rmse_3d'],'aligned':m['rmse_3d_rel'],'matched':m['matched'],'outdoor':g['groups']['outdoor']['rms'],'indoor':g['groups']['indoor']['rms'],
                'z':x['hf_z_rmse'],'jump':g['continuity']['world']['max_m'],'odom_jump':g['continuity']['odom']['max_m'],
                'tilt_p95':g['alignment']['tilt_change_deg']['nonfixed']['p95'],'coverage':g['lio_samples'],'duration':g['global_duration_s'],
                'lio_proxy':x['lio_proxy'],'gravity':x['gravity'],'hash':x['lio_sha256'],'anchor':x['anchor_events'],'actual_priors':x['actual_prior_requests_in_graph']}
    except (OSError,KeyError,ValueError):return None
variants=('single_alignment','tilt_walk','hold','posterior','split_hold','long30','long60','long120','single_alignment_time_gate') if stage=='run7' else ('fixed','soft','soft_strong')
def check(v,x,b,split=None):
    if not x or not all(b):return {'missing':False}
    avg=lambda k:sum(t[k] for t in b)/len(b)
    gates={'coverage':x['matched']==16 and x['lio_proxy']['matched']==16 and x['coverage']>=.99*min(t['coverage'] for t in b) and x['duration']>=.99*min(t['duration'] for t in b),
           'outdoor':x['outdoor']<=max(.05,avg('outdoor')+.02),'world_jump':x['jump']<=max(t['jump'] for t in b)+.05,'odom_jump':x['odom_jump']<=max(t['odom_jump'] for t in b)+.05,
           'hf_3d':x['absolute']<=.95*avg('absolute'),'hf_z':x['z']<=.95*avg('z')}
    if stage=='run7':
        gates['same_lio']=all(x['hash']==t['hash'] for t in b)
        if v in ('posterior','long30','long60','long120'):gates['anchor_applied']=x['actual_priors']>=1
        if v.startswith('long'):
            gates['split_control_improvement']=bool(split and x['absolute']<=split['absolute'] and x['z']<=.95*split['z'])
        if v=='split_hold':gates['control_only']=False
    else:
        gates['lio_z']=x['lio_proxy']['z']<=.95*sum(t['lio_proxy']['z'] for t in b)/len(b)
        gates['lio_aligned_not_worse']=x['lio_proxy']['aligned']<=sum(t['lio_proxy']['aligned'] for t in b)/len(b)+.02
    return gates
if mode=='screen':
    b=[read('baseline_rate8'),read('baseline_repeat_rate8')];assert all(b),'missing baseline'
    out={};elig=[];s=read('split_hold_rate8')
    for v in variants:
        x=read(v+'_rate8');g=check(v,x,b,s);out[v]={'metrics':x,'gates':g}
        if all(g.values()):elig.append((x['z'],x['absolute'],v))
    selected=min(elig)[2] if elig else None
    (p/'screening.json').write_text(json.dumps({'baselines':b,'candidates':out,'selected':selected},indent=2));print(selected or 'none')
elif mode=='report':
    s=json.loads((p/'screening.json').read_text());v=s['selected'];runs={d.name:read(d.name) for d in p.iterdir() if d.is_dir()}
    g=check(v,runs.get(f'{v}_rate1'),[runs.get('baseline_rate1')],runs.get('split_hold_rate1')) if v else {'no_candidate':False}
    r={'stage':stage,'screening':s,'runs':runs,'regression_gates':g,'eligible_for_review':all(g.values()),'default_config_changed':False}
    (p/'comparison.json').write_text(json.dumps(r,indent=2));print(json.dumps(r,indent=2))
else:raise ValueError(mode)
