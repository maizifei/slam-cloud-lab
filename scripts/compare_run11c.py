#!/usr/bin/env python3
"""Phase C1 structural and performance evidence. Only E1 is a candidate;
E2/R2 use raw eligibility at entry for diagnostic isolation, never promotion."""
import csv,json,math,sys,re
from pathlib import Path
root=Path(sys.argv[1])
ids=('R0','E0','R2','E1','E2')
# R0=Run11-B D0; E0=D1; R2=D2. Preregistered repeatability references.
previous={'R0':{'rmse_3d':.17422750527867772,'rmse_z':.05557389739021459,'mean_nonfixed_z':-.006899133395117692},
          'E0':{'rmse_3d':.20352256578339895,'rmse_z':.11259917336167419,'mean_nonfixed_z':.10535466900353185},
          'R2':{'rmse_3d':.11588094120842311,'rmse_z':.09845251649956337,'mean_nonfixed_z':.08903524953126844}}
previous_hash='1ea4105791682d1ffce3f54b36240c8bfc320ae3b827d65a48bdc99a30c57111'
report={'phase':'C1','sequence':'construction_seq2','rate':1,'default_config_changed':False,
        'runs':{},'integrity':{},'reference_repeatability':{},'performance_gates':{},'comparisons':{},
        'E1_eligible_for_cross_sequence_only':False,'E2_diagnostic_only':True,'E3_deferred':True}
full={}; factors={}; quality={}; structural={}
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
        raw=(name=='R2' or (name=='E2' and not prev))
        clock=float(r['last_raw_eligible' if raw else 'last_legacy_reliable'])
        expected=clock>0 and t-clock>.5
        clock_bad+=h!=expected
        request_bad+=f!=(name=='E1' and h and not prev)
        if h!=prev:edges.append({'time':t,'time_relative_s':t-t0,'hold':int(h),'last_raw_eligible':float(r['last_raw_eligible']),
                                 'last_trusted':float(r['last_quality_trusted']),'last_submitted':float(r['last_submitted'])})
        if f:requests.append(t)
        prev=h
    keys=key_events(d/'hf.log')
    actual=[k['t'] for k in keys if k['forced']]
    forced_match=(len(actual)==len(requests) and all(abs(x-y)<1e-6 for x,y in zip(sorted(actual),sorted(requests))))
    # Never silently treat intent as success. All forced requests must create one actual displacement key.
    key_rules=all((k['forced'] and k['held'] and k['age_s']>0) or (not k['forced'] and not k['held'] and k['age_s']>10.) for k in keys)
    # If backend consumes a measurement carrying Hold, logging exposes any unexpected normal rekey.
    frows=read_csv(d/'factor_events.csv')
    fm={}
    for r in frows:
        if r['status']!='buffered':continue
        fm.setdefault(r['measurement'],{})[float(r['measurement_timestamp'])]=float(r['state_timestamp'])
    gnss=fm.get('GNSS_fixed',{});lio=fm.get('LioAbsolute',{})
    qrows=read_csv(d/'gnss_quality.csv')
    q={float(r['timestamp']):{'accepted':int(r['accepted']),'sigma':[float(r[k]) for k in ('sigma_x','sigma_y','sigma_z')],'reason':r['reason']} for r in qrows}
    for k in keys:k['time_relative_s']=k['t']-t0
    # The score is computed from released output, not oracle GT in the estimator.
    metrics={'all':m['all'],'fixed':m['by_rtk_quality']['fixed'],'nonfixed':m['by_rtk_quality']['nonfixed'],
             'correction':m['correction'],'quality':m['quality'],'factors':m['factors'],
             'world_step':m['world_step'],'odom_step':m['odom_step'],'gaps':m['gaps_min_5s'],
             'checkpoints':m['checkpoints'],'lio_sha256':m['lio_sha256'],
             'hold_edges':edges,'force_requests_s':[t-t0 for t in requests],
             'alignment_keys':keys,'forced_key_count':len(actual),'hold_clock_mismatches':clock_bad,
             'force_request_mismatches':request_bad,'forced_key_matches_request':forced_match}
    checks={'strict_lio_submission_times':bool(time_order),'clock_matches':clock_bad==0,
            'request_edges_match':request_bad==0,'actual_forced_matches_requests':forced_match,
            'key_event_rules':key_rules,'key_events_present':len(keys)>0,'key_ids_unique':len({k['new'] for k in keys})==len(keys),
            'actual_forced_key_on_E1':len(actual)>0 if name=='E1' else len(actual)==0,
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
    # Separate desired horizontal preservation against same-batch D2; not a replacement for Run10 gates.
    desired={'xy_within_2cm_or_5pct_of_R2':a['rmse_xy']<=raw['all']['rmse_xy']+max(.02,.05*raw['all']['rmse_xy'])}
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
        full[name]=m; report['runs'][name]=r;structural[name]=c;factors[name]=f;quality[name]=q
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
        m=full[k]; diffs={v:m['all'][v]-old[v] for v in ('rmse_3d','rmse_z')}
        diffs['mean_nonfixed_z']=m['by_rtk_quality']['nonfixed']['mean_z']-old['mean_nonfixed_z']
        report['reference_repeatability'][k]={'delta_to_Run11B_m':diffs,
           'within_2cm_all':all(abs(v)<=.02 for v in diffs.values()),'same_lio_as_B':m['lio_sha256']==previous_hash}
    for k in ('E0','R2','E1','E2'):
        report['performance_gates'][k]=performance(full[k],ref,full['R2'])
    for a,b in [('R0','E0'),('E0','E1'),('R2','E2'),('E0','E2'),('E1','R2')]:
        report['comparisons'][a+'__'+b]={'gnss_buffered':compare(a,b,'GNSS_fixed'),'lio_buffered':compare(a,b,'LioAbsolute'),'gnss_quality':compare_quality(a,b)}
report['all_integrity_pass']=report['all_cases_complete'] and all(all(c.values()) for c in report['integrity'].values())
report['all_references_reproducible']=report['all_cases_complete'] and all(r['within_2cm_all'] and r['same_lio_as_B'] for r in report['reference_repeatability'].values())
report['E1_eligible_for_cross_sequence_only']=(report['all_integrity_pass'] and report['all_references_reproducible'] and
  report['performance_gates']['E1']['all_run10_gates_pass'] and all(report['performance_gates']['E1']['additional_horizontal_goal'].values()))
(root/'phase_c_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
summary={k:report[k] for k in ('all_cases_complete','all_integrity_pass','all_references_reproducible','reference_repeatability','integrity','performance_gates','comparisons','E1_eligible_for_cross_sequence_only')}
print(json.dumps(summary,indent=2))
for k,r in report['runs'].items():
    if r and 'all' in r:
        print(k,json.dumps({x:r[x] for x in ('all','nonfixed','correction','hold_edges','force_requests_s','forced_key_count','alignment_keys')}))
assert report['all_integrity_pass'],"C1 structural/data integrity failure (not accuracy rejection)"
