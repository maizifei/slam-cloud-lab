#!/usr/bin/env python3
"""Run11-C3-B1: actual transition model × scheduled phase.
Structural and performance gates are separate. Preserve incomplete evidence.
"""
import csv,json,math,sys,re
from pathlib import Path
import yaml
from c3_lifecycle import summarize

root=Path(sys.argv[1])
groups={'B0':('E2','PM','PP'),'B1':('Y0','YM','YP'),'B2':('D0','DM','DP')}
ids=('R0',)+tuple(k for g in groups.values() for k in g)
phases={k:s for g in groups.values() for k,s in zip(g,(0.,-2.5,2.5))}
phases['R0']=0.
walks={'B0':[.0001,.0001,.01,.03,.03,.05],
       'B1':[.0001,.0001,.001,.03,.03,.05],
       'B2':[0.,0.,0.,0.,0.,0.]}
model={k:g for g,ks in groups.items() for k in ks}
model['R0']='B0'
previous_hash='1ea4105791682d1ffce3f54b36240c8bfc320ae3b827d65a48bdc99a30c57111'
previous = {'R0': {'rmse_3d': 0.1742728353110184, 'rmse_xy': 0.16516131831177452, 'rmse_z': 0.05561258905012457, 'mean_nonfixed_z': -0.00796178728227495}, 'E2': {'rmse_3d': 0.11622056424267402, 'rmse_xy': 0.060843153040476765, 'rmse_z': 0.09902186769082191, 'mean_nonfixed_z': 0.08968350320022776}, 'PM': {'rmse_3d': 0.31991734851030773, 'rmse_xy': 0.27013703408995793, 'rmse_z': 0.17138580072732573, 'mean_nonfixed_z': 0.18008356555837787}, 'PP': {'rmse_3d': 0.3062459473187704, 'rmse_xy': 0.2824157088397132, 'rmse_z': 0.1184396371563737, 'mean_nonfixed_z': 0.11511003634505484}}
report={'phase':'C3-B1','sequence':'construction_seq2','rate':1,'lag_s':2.,
        'default_config_changed':False,'runs':{},'case_status':{},'integrity':{},
        'reference_repeatability':{},'performance_gates':{},'comparisons':{},
        'model_phase_matrix':{},'schedule_comparisons':{},'V1_unchanged_not_replayed':True,
        'long_window_heading_deferred':True,'production_promotion':False,
        'cross_sequence_eligible':False}
full={};factors={};quality={};structural={};parameters={}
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

def audit_between(d,r,name):
    """Join actual successful GTSAM inputs to the real lifecycle updates and rekeys."""
    path=d/'hf.log'
    fields=('update_id','old','new','constrained','s0','s1','s2','s3','s4','s5',
            'dx','dy','dz','both_present','e0','e1','e2','e3','e4','e5')
    rows=[];errors=[]
    for line in path.open(errors='replace'):
        if 'HF_C3B_DIAG_EXCEPTION,' in line:
            errors.append(line.strip())
        if 'HF_C3B_BETWEEN,' not in line:continue
        v=line.split('HF_C3B_BETWEEN,',1)[1].strip().split(',')
        if len(v)!=len(fields):raise ValueError('malformed actual r-r factor row: '+line[:220])
        types=[int]*4+[float]*9+[int]+[float]*6
        row=dict(zip(fields,(ty(x) for ty,x in zip(types,v))))
        if not all(math.isfinite(x) for x in row.values()):raise ValueError('nonfinite r-r factor row')
        rows.append(row)
    with (d/'c3b_reference_between.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
    edges={(x['old'],x['new']):x for x in rows}
    key_events={(x['old'],x['new']):x for x in r['alignment_keys']}
    key_inputs={(int(x['update_id']),int(x['key'])):x for x in read_csv(d/'c3_keys.csv')}
    clocks={int(x['id']):float(x['effective_latest']) for x in read_csv(d/'c3_updates.csv')}
    # Cross-reference new r insertion and observed old r state at same actual update.
    def has_states(x):
        a=key_inputs.get((x['update_id'],x['old']),{})
        b=key_inputs.get((x['update_id'],x['new']),{})
        return bool(a and b and float(a['before'])>=0 and float(a['after'])>=0
                    and float(b['before'])<0 and float(b['after'])>=0)
    expected=walks[model[name]]
    checks={'between_no_diagnostic_exception':not errors,
            'between_nonempty_unique_exact_keys':bool(rows) and len(edges)==len(rows) and edges.keys()==key_events.keys(),
            'between_actual_noise_matches':all(x['constrained']==int(model[name]=='B2') and
                all(abs(x['s'+str(i)]-s)<=1e-12 for i,s in enumerate(expected)) for x in rows),
            'between_update_and_rekey_join':all(x['update_id'] in clocks and has_states(x) and x['both_present']==1 and
                (k in key_events and max(abs(x[a]-v) for a,v in zip(('dx','dy','dz'),key_events[k]['delta_m']))<=1e-8)
                for k,x in edges.items())}
    # Note: residuals are at the FIRST successful update only, not posterior joint
    # marginals or a proof of exact equality at every subsequent nonlinear iteration.
    e_rot=lambda x:math.sqrt(sum(x['e'+str(i)]**2 for i in range(3)))
    e_tra=lambda x:math.sqrt(sum(x['e'+str(i)]**2 for i in range(3,6)))
    measured=[x for x in rows if x['both_present']==1]
    maxrot=max((e_rot(x) for x in measured),default=None)
    maxtra=max((e_tra(x) for x in measured),default=None)
    # At finite nonlinear solver tolerance, an equality constraint is not the
    # same as exact mathematical equality. This is a diagnostic behavior gate.
    equal=(bool(measured) and len(measured)==len(rows) and maxrot<=1e-4 and maxtra<=1e-4) if model[name]=='B2' else None
    bykey={}
    for a in read_csv(d/'c3_alignment_states.csv'):
        bykey.setdefault(int(a['key']),[]).append(a)
    ev=[]
    for k,x in edges.items():
        before=bykey.get(k[0],[]);after=bykey.get(k[1],[])
        if not before or not after or k not in key_events:continue
        a,b=before[-1],after[0]
        if float(a['c22'])<0 or float(b['c22'])<0:raise ValueError('negative centered yaw tangent covariance')
        ev.append({'old':k[0],'new':k[1],'rekey_s':key_events[k]['time_relative_s'],
                   'yaw_before_deg':math.degrees(float(a['yaw_rad'])),'yaw_after_deg':math.degrees(float(b['yaw_rad'])),
                   'sigma_before_deg':math.degrees(math.sqrt(float(a['c22']))),
                   'sigma_after_deg':math.degrees(math.sqrt(float(b['c22']))),
                   'posterior_error_rot_rad':e_rot(x),'posterior_error_trans_m':e_tra(x)})
    return {'expected_sigmas':expected,'n_edges':len(rows),'n_constrained':sum(x['constrained'] for x in rows),
            'n_joint_estimates':len(measured),'max_first_update_rot_error_rad':maxrot,
            'max_first_update_trans_error_m':maxtra,'deterministic_residual_gate_1e4':equal,
            'covariance_transitions':ev,'exceptions':errors},checks

for name in ids:
    d=root/name
    status=(d/'status.txt').read_text().strip() if (d/'status.txt').exists() else 'missing'
    report['case_status'][name]=status
    if status!='pass':
        report['runs'][name]=None;continue
    try:
        m=json.loads((d/'run10_metrics.json').read_text());r,c,f,q=check_one(name,d,m)
        life,lc=summarize(d,r,2.);r['lifecycle']=life
        params=yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
        a=params['adapter']
        c['params_lag_matches']=float(params.get('graph_params',{}).get('realTimeSmootherLag',2.))==2.
        c['vertical_weight_disabled']=not a.get('vertical_weight_enabled',False)
        c['phase_param_matches']=float(a.get('reference_phase_shift_s',0.))==phases[name]
        c['walk_param_matches']=a['walk']==walks[model[name]]
        c['no_forced_or_tilt_prior']=not a.get('force_outage_boundary_keyframe',False) and not any('HF_TILT_PRIOR,' in l for l in (d/'hf.log').open(errors='replace'))
        c['hold_policy_matches']=a.get('alignment_policy')=='hold' and (name=='R0' or
            (a.get('gnss_quality_mode')=='recovery' and a.get('hold_clock_mode')=='raw_entry_trusted_exit'))
        c.update({'c3_'+k:v for k,v in lc.items()})
        try:
            edges,ec=audit_between(d,r,name)
            r['reference_between']=edges;c.update(ec)
        except Exception as e:
            r['reference_between']={'error':str(e)};c['between_audit_parsed']=False
        full[name]=m;report['runs'][name]=r;structural[name]=c;factors[name]=f;quality[name]=q;parameters[name]=params
    except Exception as e:
        report['runs'][name]={'error':str(e)}

# Preserve every completed case's internal status, even if another failed.
ref=full.get('R0')
raw=full.get('E2')
for k,m in full.items():
    c=structural[k].copy()
    c['complete_checkpoints']=m['all']['n']==m['total_checkpoints']==16
    c['same_lio_as_C3A']=m['lio_sha256']==previous_hash
    c['coverage']=m['lio_samples']>=.98*m['expected_lio_scans']
    if ref:
        c.update({'same_lio':m['lio_sha256']==ref['lio_sha256'],
                  'same_cp_ids':m['all']['ids']==ref['all']['ids'],
                  'global_duration':m['global_duration_s']>=.99*ref['global_duration_s'],
                  'fixed_ids':m['by_rtk_quality']['fixed']['ids']==ref['by_rtk_quality']['fixed']['ids'],
                  'nonfixed_ids':m['by_rtk_quality']['nonfixed']['ids']==ref['by_rtk_quality']['nonfixed']['ids'],
                  'same_raw_gaps':[(g['start_s'],g['end_s'],g['recovered']) for g in m['gaps_min_5s']]==[(g['start_s'],g['end_s'],g['recovered']) for g in ref['gaps_min_5s']]})
    if k!='R0' and raw:
        # All nonexperimental parameters identical to E2 (except output path).
        def common(p):
            import copy
            x=copy.deepcopy(p)
            for key in ('walk','reference_phase_shift_s','output_dir'):x['adapter'].pop(key,None)
            return x
        c['params_isolated']=common(parameters[k])==common(parameters['E2'])
    report['integrity'][k]=c
    if k in previous:
        old=previous[k];diffs={v:m['all'][v]-old[v] for v in ('rmse_3d','rmse_xy','rmse_z')}
        diffs['mean_nonfixed_z']=m['by_rtk_quality']['nonfixed']['mean_z']-old['mean_nonfixed_z']
        report['reference_repeatability'][k]={'delta_to_Run11C3A_m':diffs,'within_2cm_all':all(abs(v)<=.02 for v in diffs.values()),
            'same_lio_as_C3A':m['lio_sha256']==previous_hash}
    if k!='R0' and ref and raw:
        q=performance(m,ref,raw)
        e2g=performance(m,raw,raw)['run10_gates']
        # Keep height and 3D results visible, separate from C3-B1 mechanism screening.
        q['nonvertical_stability_vs_E2']={key:v for key,v in e2g.items()
            if key not in ('3d_noninferior','z_noninferior','nonfixed_noninferior')}
        q['all_nonvertical_stability_vs_E2']=all(q['nonvertical_stability_vs_E2'].values())
        report['performance_gates'][k]=q

for group,(nom,neg,pos) in groups.items():
    for other in (neg,pos):
        if nom not in full or other not in full:continue
        keys=report['runs'][other]['alignment_keys'];base=report['runs'][nom]['alignment_keys']
        report['integrity'][other]['phase_prefix_identical']=len(keys)>=6 and len(base)>=6 and all(
            a['old']==b['old'] and abs(a['t']-b['t'])<1e-6 for a,b in zip(keys[:5],base[:5]))
        report['integrity'][other]['phase_event_shifted']=len(keys)>=6 and len(base)>=6 and abs(
            keys[5]['t']-base[5]['t']-phases[other])<=.22
    runs={}
    for name in (nom,neg,pos):
        if name not in full:continue
        r=report['runs'][name];life=r['lifecycle'];sn=life['alignment_snapshots']
        runs[name]={'xy_m':r['all']['rmse_xy'],'3d_m':r['all']['rmse_3d'],'z_m':r['all']['rmse_z'],
                    'yaw_at_120_deg':sn.get('120',{}).get('yaw_deg'),'yaw_at_573_deg':sn.get('573',{}).get('yaw_deg'),
                    'nonfixed_mean_z_m':r['nonfixed']['mean_z'],'boundary':life['boundary'],
                    'reference_between':r.get('reference_between')}
    row={'cases':runs,'complete':len(runs)==3}
    if row['complete']:
        xy=[runs[k]['xy_m'] for k in (nom,neg,pos)]
        row.update({'xy_min_m':min(xy),'xy_max_m':max(xy),'xy_range_m':max(xy)-min(xy),
                    'negative_phase_delta_xy_m':xy[1]-xy[0],'positive_phase_delta_xy_m':xy[2]-xy[0],
                    'phase_spread_le_2cm':max(xy)-min(xy)<=.02,
                    'worst_xy_le_8p1cm':max(xy)<=.081,
                    'worst_run10_gate_pass':all(report['performance_gates'].get(k,{}).get('all_run10_gates_pass',False) for k in (nom,neg,pos)),
                    'all_integrity':all(all(report['integrity'][k].values()) for k in (nom,neg,pos)),
                    'all_nonvertical_stability_vs_E2':all(report['performance_gates'].get(k,{}).get('all_nonvertical_stability_vs_E2',False) for k in (nom,neg,pos)),
                    'all_deterministic_residual_pass':all(runs[k]['reference_between'].get('deterministic_residual_gate_1e4') is True for k in (nom,neg,pos)) if group=='B2' else None})
        row['horizontal_mechanism_goal']=row['phase_spread_le_2cm'] and row['worst_xy_le_8p1cm'] and row['all_integrity'] and row['all_nonvertical_stability_vs_E2'] and (group!='B2' or row['all_deterministic_residual_pass'])
    report['model_phase_matrix'][group]=row

pairs=[('R0','E2')]
for nom,neg,pos in groups.values():pairs.extend(((nom,neg),(nom,pos)))
for new in ('B1','B2'):
    pairs.extend(zip(groups['B0'],groups[new]))
for a,b in pairs:
    if a in full and b in full:
        report['comparisons'][a+'__'+b]={'gnss_buffered':compare(a,b,'GNSS_fixed'),
            'lio_buffered':compare(a,b,'LioAbsolute'),'gnss_quality':compare_quality(a,b)}
        ar,br=report['runs'][a],report['runs'][b]
        ak,bk=ar['alignment_keys'],br['alignment_keys']
        report['schedule_comparisons'][a+'__'+b]={
            'a_rekeys':len(ak),'b_rekeys':len(bk),
            'a_hold_edges':[(e['time_relative_s'],e['hold']) for e in ar['hold_edges']],
            'b_hold_edges':[(e['time_relative_s'],e['hold']) for e in br['hold_edges']],
            'identical_rekey_schedule':len(ak)==len(bk) and all(x['new']==y['new'] and abs(x['t']-y['t'])<1e-6 for x,y in zip(ak,bk))
        }

report['all_cases_complete']=all(k in full for k in ids)
report['all_integrity_pass']=report['all_cases_complete'] and all(all(c.values()) for c in report['integrity'].values())
report['all_references_reproducible']=all(k in report['reference_repeatability'] and report['reference_repeatability'][k]['within_2cm_all'] and report['reference_repeatability'][k]['same_lio_as_C3A'] for k in previous)
report['mechanism_interpretation_ready']=report['all_integrity_pass'] and report['all_references_reproducible']
(root/'phase_c3b_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
print(json.dumps({k:report[k] for k in ('case_status','all_cases_complete','all_integrity_pass','all_references_reproducible','reference_repeatability','integrity','performance_gates','comparisons','schedule_comparisons','model_phase_matrix','mechanism_interpretation_ready')},indent=2))
# Performance failure, including an unstable exact equality realization, is not a hidden success;
# preserve metrics and mark diagnostic goal false. Missing/invalid structural evidence fails CI.
assert report['all_integrity_pass'], 'C3-B1 structural/data/factor lifecycle failure (not performance rejection)'
