#!/usr/bin/env python3
"""Run11-C3-A: factorial lag/phase and actual graph lifecycle evidence.
No production promotion. Performance results and structural evidence are separate.
"""
import csv,json,math,sys,re
from pathlib import Path
import yaml
from c3_lifecycle import summarize
root=Path(sys.argv[1])
ids=('R0','E2','PM','PP','N1','P1','N4','P4')
phases={'PM':-2.5,'PP':2.5,'P1':2.5,'P4':2.5}
lags={'R0':2.,'E2':2.,'PM':2.,'PP':2.,'N1':1.,'P1':1.,'N4':4.,'P4':4.}
previous_hash='1ea4105791682d1ffce3f54b36240c8bfc320ae3b827d65a48bdc99a30c57111'
previous = {'R0': {'rmse_3d': 0.17441821999507096, 'rmse_xy': 0.16527588685708394, 'rmse_z': 0.05572788072278868, 'mean_nonfixed_z': -0.007361874126471635}, 'E2': {'rmse_3d': 0.11558689122627155, 'rmse_xy': 0.06150848453270718, 'rmse_z': 0.09786233061726894, 'mean_nonfixed_z': 0.08852780818194088}, 'PM': {'rmse_3d': 0.3201057135060841, 'rmse_xy': 0.2701491325483813, 'rmse_z': 0.17171812368703634, 'mean_nonfixed_z': 0.1803237030007512}, 'PP': {'rmse_3d': 0.30617088283396315, 'rmse_xy': 0.28210174576084235, 'rmse_z': 0.1189924978055904, 'mean_nonfixed_z': 0.11545186282178467}}
report={'phase':'C3-A','sequence':'construction_seq2','rate':1,'default_config_changed':False,
        'runs':{},'integrity':{},'reference_repeatability':{},'performance_gates':{},'comparisons':{},
        'lag_phase_matrix':{},'yaw_stabilization_deferred':True,'V1_unchanged_not_replayed':True,
        'production_promotion':False,'cross_sequence_eligible':False}
full={};factors={};quality={};structural={}
def read_csv(p):
    with p.open() as f:return list(csv.DictReader(f))
def as_bool(v):return int(v)==1
def key_events(p):
    out=[]
    for line in p.read_text(errors='replace').splitlines():
        if 'HF_ALIGN_KEY,' not in line:continue
        v=line.split('HF_ALIGN_KEY,',1)[1].split(',')
        if len(v)!=11:raise ValueError(f'malformed alignment event: {line[:200]}')
        frame,t,old,new,age,forced,held,active,dx,dy,dz=v
        if frame!='lio_world':continue
        out.append({'t':float(t),'old':int(old),'new':int(new),'age_s':float(age),
                    'forced':as_bool(forced),'held':as_bool(held),'old_active':as_bool(active),
                    'delta_m':[float(dx),float(dy),float(dz)]})
    return out
def check_one(name,d,m):
    rows=read_csv(d/'hold_decisions.csv')
    if not rows:raise ValueError('missing hold decisions')
    t0=m['checkpoints'][0]['t']-m['checkpoints'][0]['t_relative_s']
    edges=[]; requests=[]; prev=False; clock_bad=0; request_bad=0; time_order=True; last=-math.inf
    for r in rows:
        t=float(r['timestamp']);h=as_bool(r['hold']);f=as_bool(r['force_keyframe_request'])
        time_order &= t>last;last=t
        raw=(name!='R0' and not prev)
        clock=float(r['last_raw_eligible' if raw else 'last_legacy_reliable'])
        expected=clock>0 and t-clock>.5
        clock_bad+=h!=expected
        request_bad+=f
        if h!=prev:edges.append({'time':t,'time_relative_s':t-t0,'hold':int(h),'last_raw_eligible':float(r['last_raw_eligible']),
                                 'last_trusted':float(r['last_quality_trusted']),'last_submitted':float(r['last_submitted'])})
        if f:requests.append(t)
        prev=h
    keys=key_events(d/'hf.log')
    actual=[k['t'] for k in keys if k['forced']]
    forced_match=(len(actual)==len(requests) and all(abs(x-y)<1e-6 for x,y in zip(sorted(actual),sorted(requests))))
    # Never silently treat intent as success. All forced requests must create one actual displacement key.
    idx=lambda k:k & ((1<<56)-1)
    expected_shift=phases.get(name,0.)
    key_rules=all(not k['forced'] and not k['held'] and k['age_s']>(
        10.+(expected_shift if idx(k['old'])==5 else 0.)) for k in keys)
    key_chain=all(a['new']==b['old'] and abs(b['t']-a['t']-b['age_s'])<1e-6 for a,b in zip(keys,keys[1:]))
    phase_keys=[k for k in keys if idx(k['old'])==5]
    phase_log=[]
    for line in (d/'hf.log').read_text(errors='replace').splitlines():
        if 'HF_ALIGN_PHASE,' not in line:continue
        t,old,new,shift,threshold=line.split('HF_ALIGN_PHASE,',1)[1].split(',')
        phase_log.append({'t':float(t),'old':int(old),'new':int(new),'shift_s':float(shift),'threshold_s':float(threshold)})
    phase_actual=(len(phase_keys)==1 and idx(phase_keys[0]['new'])==6 and
        10.+expected_shift < phase_keys[0]['age_s'] <= 10.+expected_shift+.22)
    phase_logged=(len(phase_log)==1 and phase_log[0]['shift_s']==expected_shift and
        phase_log[0]['threshold_s']==10.+expected_shift and len(phase_keys)==1 and
        abs(phase_log[0]['t']-phase_keys[0]['t'])<1e-6 and
        phase_log[0]['old']==phase_keys[0]['old'] and phase_log[0]['new']==phase_keys[0]['new']) if expected_shift else not phase_log
    # If backend consumes a measurement carrying Hold, logging exposes any unexpected normal rekey.
    frows=read_csv(d/'factor_events.csv')
    fm={}
    for r in frows:
        if r['status']!='buffered':continue
        fm.setdefault(r['measurement'],{})[float(r['measurement_timestamp'])]=float(r['state_timestamp'])
    gnss=fm.get('GNSS_fixed',{});lio=fm.get('LioAbsolute',{})
    qrows=read_csv(d/'gnss_quality.csv')
    q={float(r['timestamp']):{'accepted':int(r['accepted']),'sigma':[float(r[k]) for k in ('sigma_x','sigma_y','sigma_z')],'reason':r['reason']} for r in qrows}
    vertical_rows=read_csv(d/'gnss_vertical.csv')
    vs={float(r['timestamp']):r for r in vertical_rows}
    expected_v={float(r['timestamp']):r for r in qrows if r['reason']!='lio_unavailable'}
    v_consistent=len(vs)==len(vertical_rows) and vs.keys()==expected_v.keys()
    valid_logic=True;correct_weight=True;sigma_consistent=True;weights=[];eligible=[]
    for t,row in vs.items():
        f=lambda k:float(row[k])
        model=as_bool(row['model_valid']);normal=as_bool(row['normal_trusted'])
        expected_model=(f('alignment_state_t')>0 and 0<=t-f('alignment_state_t')<=.5 and
          f('alignment_state_t')<=f('alignment_report_t')<=f('process_t') and 0<=f('lio_age')<=.2)
        valid_logic &= model==expected_model and (not normal or (row['reason']=='innovation_pass' and as_bool(row['accepted'])))
        valid_logic &= all(math.isfinite(f(k)) for k in ('gnss_z','hf_pred_z','aligned_lio_z','residual_z_hf','residual_z_lio','sigma_z_before','sigma_z_after','multiplier'))
        valid_logic &= abs(f('residual_z_hf')-(f('gnss_z')-f('hf_pred_z')))<1e-9 and (not model or abs(f('residual_z_lio')-(f('gnss_z')-f('aligned_lio_z')))<1e-9)
        wanted=math.sqrt(min(9.,max(1.,abs(f('residual_z_lio'))/(1.345*f('sigma_z_before'))))) if name=='V1' and normal and model and f('sigma_z_before')>0 else 1.
        correct_weight &= abs(f('multiplier')-wanted)<1e-9 and abs(f('sigma_z_after')-f('sigma_z_before')*wanted)<1e-9 and f('sigma_x_before')==f('sigma_x_after') and f('sigma_y_before')==f('sigma_y_after')
        qr=expected_v.get(t)
        sigma_consistent &= qr is not None and row['accepted']==qr['accepted'] and row['reason']==qr['reason'] and all(float(qr['sigma_'+axis])==f('sigma_'+axis+'_after') for axis in ('x','y','z'))
        if normal and model:
            eligible.append((t-t0,f('residual_z_lio'),f('residual_z_hf')))
        if f('multiplier')>1.+1e-12:
            weights.append({'t_s':t-t0,'scale':f('multiplier'),'residual_z_m':f('residual_z_lio')})
    gap_start=m['gaps_min_5s'][0]['start_s'] if m['gaps_min_5s'] else float('inf')
    pre_gap_weights=[w for w in weights if w['t_s']<gap_start]
    # Produce the same diagnostic slices as C2-A, now using actual callback values.
    windows={}
    for start,end in [(80,90),(90,100),(100,105),(105,108),(108,110.05)]:
        selected=[r for r in eligible if start<=r[0]<end]
        windows[f'{start}-{end}']={'n':len(selected),'mean_lio_z_m':sum(r[1] for r in selected)/len(selected) if selected else None,
            'mean_hf_z_m':sum(r[2] for r in selected)/len(selected) if selected else None}
    for k in keys:k['time_relative_s']=k['t']-t0
    # The score is computed from released output, not oracle GT in the estimator.
    metrics={'all':m['all'],'fixed':m['by_rtk_quality']['fixed'],'nonfixed':m['by_rtk_quality']['nonfixed'],
             'correction':m['correction'],'quality':m['quality'],'factors':m['factors'],
             'world_step':m['world_step'],'odom_step':m['odom_step'],'gaps':m['gaps_min_5s'],
             'checkpoints':m['checkpoints'],'lio_sha256':m['lio_sha256'],
             'hold_edges':edges,'force_requests_s':[t-t0 for t in requests],
             'alignment_keys':keys,'forced_key_count':len(actual),'hold_clock_mismatches':clock_bad,
             'force_request_mismatches':request_bad,'forced_key_matches_request':forced_match,
             'phase_shift_log':phase_log,'vertical_diagnostics':{'rows':len(vs),'normal_trusted_valid':len(eligible),
               'weight_changes':weights,'pre_first_gap_weight_changes':len(pre_gap_weights),'max_multiplier':max((w['scale'] for w in weights),default=1.),
               'pre_outage_windows':windows}}
    checks={'strict_lio_submission_times':bool(time_order),'clock_matches':clock_bad==0,
            'request_edges_match':request_bad==0,'actual_forced_matches_requests':forced_match,
            'key_event_rules':key_rules,'key_events_present':len(keys)>0,'key_ids_unique':len({k['new'] for k in keys})==len(keys),
            'no_forced_keys':not actual,'key_chain_consistent':key_chain,'phase_transition_actual':phase_actual,'phase_log_matches':phase_logged,
            'vertical_rows_match_quality':v_consistent,'vertical_model_validity':valid_logic,
            'vertical_sigma_matches_quality':sigma_consistent,'vertical_multiplier_correct':correct_weight,
            'vertical_evidence_present':name=='R0' or len(eligible)>0,
            'vertical_weight_exercised':len(pre_gap_weights)>0 if name=='V1' else len(weights)==0,
            'buffered_factor_logs_match':len(gnss)==m['factors']['GNSS_fixed']['buffered'] and len(lio)==m['factors']['LioAbsolute']['buffered'],
            'key_measurements_buffered':all(k['t'] in lio for k in keys),
            'quality_log_present':name=='R0' or len(q)>0}
    return metrics,checks,fm,q
def performance(m,ref,raw):
    a=m['all'];b=ref['all'];corr=lambda z:z['correction']['position_m']['max'];rot=lambda z:z['correction']['rotation_deg']['max']
    p={'3d_noninferior':a['rmse_3d']<=b['rmse_3d']+max(.02,.05*b['rmse_3d']),
       'z_noninferior':a['rmse_z']<=b['rmse_z']+max(.02,.05*b['rmse_z']),
       'fixed_noninferior':m['by_rtk_quality']['fixed']['rmse_3d']<=ref['by_rtk_quality']['fixed']['rmse_3d']+.02,
       'nonfixed_noninferior':m['by_rtk_quality']['nonfixed']['rmse_z']<=ref['by_rtk_quality']['nonfixed']['rmse_z']+.02,
       'correction_not_worse':corr(m)<=corr(ref)+.05,'rotation_not_worse':rot(m)<=rot(ref)+.5,
       'local_step_not_worse':m['odom_step']['max_m']<=ref['odom_step']['max_m']+.05,
       'gnss_factor_coverage':m['factors']['GNSS_fixed']['buffered']>=.8*ref['factors']['GNSS_fixed']['buffered'],
       'quality_log_present':m['quality']['rows']>0}
    for i,g in enumerate(m['gaps_min_5s']):
        if not g['recovered']:continue
        rg=ref['gaps_min_5s'][i]
        for h in ('rtk_return_20s','until_next_gap'):
            va=g['recovery_quality'][h]['position_m']['max'];vr=rg['recovery_quality'][h]['position_m']['max']
            p[f'gap_{i+1}_{h}']=va is not None and vr is not None and va<=vr+.05
    # Preserve the horizontal gain of same-batch E2 in each ablation.
    desired={'xy_within_2cm_or_5pct_of_E2':a['rmse_xy']<=raw['all']['rmse_xy']+max(.02,.05*raw['all']['rmse_xy'])}
    return {'run10_gates':p,'all_run10_gates_pass':all(p.values()),'additional_horizontal_goal':desired}
def compare(a,b,measurement):
    x=factors[a].get(measurement,{});y=factors[b].get(measurement,{})
    common=x.keys()&y.keys();ds=[abs(x[t]-y[t]) for t in common]
    return {'a_only':len(x.keys()-y.keys()),'b_only':len(y.keys()-x.keys()),'common':len(common),
            'state_association_diff_gt_1us':sum(d>1e-6 for d in ds),'max_association_delta_s':max(ds) if ds else None}
def compare_quality(a,b):
    x=quality[a];y=quality[b];common=x.keys()&y.keys()
    return {'a_only':len(x.keys()-y.keys()),'b_only':len(y.keys()-x.keys()),'common':len(common),
            'acceptance_differences':sum(x[t]['accepted']!=y[t]['accepted'] for t in common),
            'reason_differences':sum(x[t]['reason']!=y[t]['reason'] for t in common),
            'max_sigma_difference_m':max((abs(i-j) for t in common for i,j in zip(x[t]['sigma'],y[t]['sigma'])),default=None)}
for name in ids:
    d=root/name
    if not (d/'status.txt').exists() or (d/'status.txt').read_text().strip()!='pass':
        report['runs'][name]=None;continue
    try:
        m=json.loads((d/'run10_metrics.json').read_text()); r,c,f,q=check_one(name,d,m)
        life,lc=summarize(d,r,lags[name]);r['lifecycle']=life
        params=yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
        c['params_lag_matches']=float(params.get('graph_params',{}).get('realTimeSmootherLag',2.))==lags[name]
        c['vertical_weight_disabled']=not params['adapter'].get('vertical_weight_enabled',False)
        c['phase_param_matches']=float(params['adapter'].get('reference_phase_shift_s',0.))==phases.get(name,0.)
        c.update({'c3_'+k:v for k,v in lc.items()})
        full[name]=m;report['runs'][name]=r;structural[name]=c;factors[name]=f;quality[name]=q
    except Exception as e:
        report['runs'][name]={'error':str(e)}
report['all_cases_complete']=all(k in full for k in ids)
if report['all_cases_complete']:
    ref=full['R0']; refg=[(g['start_s'],g['end_s'],g['recovered']) for g in ref['gaps_min_5s']]
    for k,m in full.items():
        c=structural[k].copy()
        c.update({'complete_checkpoints':m['all']['n']==m['total_checkpoints'] and m['all']['ids']==ref['all']['ids'],
                  'same_lio':m['lio_sha256']==ref['lio_sha256'],
                  'coverage':m['lio_samples']>=.98*m['expected_lio_scans'] and m['global_duration_s']>=.99*ref['global_duration_s'],
                  'fixed_ids':m['by_rtk_quality']['fixed']['ids']==ref['by_rtk_quality']['fixed']['ids'],
                  'nonfixed_ids':m['by_rtk_quality']['nonfixed']['ids']==ref['by_rtk_quality']['nonfixed']['ids'],
                  'same_raw_gaps':[(g['start_s'],g['end_s'],g['recovered']) for g in m['gaps_min_5s']]==refg})
        report['integrity'][k]=c
    for k,old in previous.items():
        m=full[k];diffs={v:m['all'][v]-old[v] for v in ('rmse_3d','rmse_xy','rmse_z')}
        diffs['mean_nonfixed_z']=m['by_rtk_quality']['nonfixed']['mean_z']-old['mean_nonfixed_z']
        report['reference_repeatability'][k]={'delta_to_Run11C2_m':diffs,'within_2cm_all':all(abs(v)<=.02 for v in diffs.values()),
            'same_lio_as_C2':m['lio_sha256']==previous_hash}
    for k in ids[1:]:report['performance_gates'][k]=performance(full[k],ref,full['E2'])
    pairs=[('E2','PM'),('E2','PP'),('N1','P1'),('N4','P4')]
    for nominal,case in pairs:
        keys=report['runs'][case]['alignment_keys'];base=report['runs'][nominal]['alignment_keys']
        report['integrity'][case]['phase_prefix_identical']=len(keys)>=6 and len(base)>=6 and all(
            a['old']==b['old'] and abs(a['t']-b['t'])<1e-6 for a,b in zip(keys[:5],base[:5]))
        report['integrity'][case]['phase_event_shifted']=len(keys)>=6 and len(base)>=6 and abs(
            keys[5]['t']-base[5]['t']-phases[case])<=.22
    for a,b in [('R0','E2'),*pairs,('E2','N1'),('E2','N4'),('PP','P1'),('PP','P4')]:
        report['comparisons'][a+'__'+b]={'gnss_buffered':compare(a,b,'GNSS_fixed'),'lio_buffered':compare(a,b,'LioAbsolute'),'gnss_quality':compare_quality(a,b)}
    for lag,nom,pos in [(1.,'N1','P1'),(2.,'E2','PP'),(4.,'N4','P4')]:
        def subset(name):
            r=report['runs'][name];life=r['lifecycle'];return {'id':name,'3d_m':r['all']['rmse_3d'],'xy_m':r['all']['rmse_xy'],
                'z_m':r['all']['rmse_z'],'boundary':life['boundary'],'yaw_at_120_deg':life['alignment_snapshots'].get('120',{}).get('yaw_deg'),
                'yaw_at_300_deg':life['alignment_snapshots'].get('300',{}).get('yaw_deg')}
        delta=full[pos]['all']['rmse_xy']-full[nom]['all']['rmse_xy']
        report['lag_phase_matrix'][str(lag)]={'nominal':subset(nom),'positive_phase':subset(pos),'phase_xy_delta_m':delta,
            'phase_xy_within_2cm_or_5pct':abs(delta)<=max(.02,.05*full[nom]['all']['rmse_xy'])}
    report['phase_lag_interaction_delta_m']={k:row['phase_xy_delta_m']-report['lag_phase_matrix']['2.0']['phase_xy_delta_m']
         for k,row in report['lag_phase_matrix'].items() if k!='2.0'}
report['all_integrity_pass']=report['all_cases_complete'] and all(all(c.values()) for c in report['integrity'].values())
report['all_references_reproducible']=report['all_cases_complete'] and all(r['within_2cm_all'] and r['same_lio_as_C2'] for r in report['reference_repeatability'].values())
(root/'phase_c3_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
summary={k:report[k] for k in ('all_cases_complete','all_integrity_pass','all_references_reproducible','reference_repeatability','integrity','performance_gates','comparisons','lag_phase_matrix')}
print(json.dumps(summary,indent=2))
for k,r in report['runs'].items():
    if r and 'all' in r:
        print(k,json.dumps({x:r[x] for x in ('all','nonfixed','correction','hold_edges','alignment_keys')}))
        print('lifecycle',r['lifecycle']['boundary'])
assert report['all_integrity_pass'],"C3 structural/data/lifecycle integrity failure (not performance rejection)"
