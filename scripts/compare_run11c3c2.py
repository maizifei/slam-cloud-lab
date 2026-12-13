#!/usr/bin/env python3
"""Run11-C3-B3: height and tilt diagnostic, nominal schedule.
Structural and performance gates are separate. Preserve incomplete evidence.
"""
import csv,json,math,sys,re
from pathlib import Path
import yaml
from c3_lifecycle import summarize

root=None
groups={'Txyz_V1':('V0',)}
ids=('R0',)+tuple(k for g in groups.values() for k in g)
phases={k:0. for k in ids}
phases['R0']=0.
walks={'R0':[.0001,.0001,.01,.03,.03,.05],
       'Y':[.0001,.0001,.001,.03,.03,.05],
       'Txy':[.0001,.0001,.001,.003,.003,.05],
       'Txyz':[.0001,.0001,.001,.003,.003,.005],
       'Txyz_V1':[.0001,.0001,.001,.003,.003,.005]}
model={k:g for g,ks in groups.items() for k in ks}
model['R0']='R0'
def vertical_enabled(name):return name in groups['Txyz_V1']
def startup_walk(name):return walks['R0' if name=='R0' else 'Y']
previous_hash='1ea4105791682d1ffce3f54b36240c8bfc320ae3b827d65a48bdc99a30c57111'
previous = {'R0': {'rmse_3d': 0.17647826047903692, 'rmse_xy': 0.16714734154232996, 'rmse_z': 0.056624576263655184, 'mean_nonfixed_z': -0.0058161983828138265}, 'V0': {'rmse_3d': 0.1334974527936625, 'rmse_xy': 0.06829256384119628, 'rmse_z': 0.11470699902966812, 'mean_nonfixed_z': 0.09975209567237296}}
report={'phase':'C3-C2','sequence':'construction_seq2','rate':1,'lag_s':2.,
        'default_config_changed':False,'runs':{},'case_status':{},'integrity':{},
        'reference_repeatability':{},'performance_gates':{},'comparisons':{},
        'model_phase_matrix':{},'initialization_comparisons':{},'schedule_comparisons':{},'V1_algorithm_unchanged':True,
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
        valid_logic &= model==expected_model and normal==(row['reason']=='innovation_pass' and row['state']=='trusted' and as_bool(row['accepted']))
        valid_logic &= all(math.isfinite(f(k)) for k in ('gnss_z','hf_pred_z','aligned_lio_z','residual_z_hf','residual_z_lio','sigma_z_before','sigma_z_after','multiplier'))
        valid_logic &= abs(f('residual_z_hf')-(f('gnss_z')-f('hf_pred_z')))<1e-9 and (not model or abs(f('residual_z_lio')-(f('gnss_z')-f('aligned_lio_z')))<1e-9)
        wanted=math.sqrt(min(9.,max(1.,abs(f('residual_z_lio'))/(1.345*f('sigma_z_before'))))) if vertical_enabled(name) and normal and model and f('sigma_z_before')>0 else 1.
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
               'pre_outage_windows':windows,'pre_gap_weight_exercised':len(pre_gap_weights)>0}}
    checks={'strict_lio_submission_times':bool(time_order),'clock_matches':clock_bad==0,
            'request_edges_match':request_bad==0,'actual_forced_matches_requests':forced_match,
            'key_event_rules':key_rules,'key_events_present':len(keys)>0,'key_ids_unique':len({k['new'] for k in keys})==len(keys),
            'no_forced_keys':not actual,'key_chain_consistent':key_chain,'phase_transition_actual':phase_actual,'phase_log_matches':phase_logged,
            'vertical_rows_match_quality':v_consistent,'vertical_model_validity':valid_logic,
            'vertical_sigma_matches_quality':sigma_consistent,'vertical_multiplier_correct':correct_weight,
            'vertical_evidence_present':name=='R0' or len(eligible)>0,
            'vertical_weight_disabled_no_changes':vertical_enabled(name) or len(weights)==0,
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
    # Preserve the horizontal gain of same-batch X0 in each ablation.
    desired={'xy_within_2cm_or_5pct_of_X0':a['rmse_xy']<=raw['all']['rmse_xy']+max(.02,.05*raw['all']['rmse_xy'])}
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
    lock=r['heading_initialization']['timestamp']
    def expected_for(k):
        return startup_walk(name) if key_events[k]['t']<=lock else expected
    pre=[x for k,x in edges.items() if k in key_events and key_events[k]['t']<=lock]
    post=[x for k,x in edges.items() if k in key_events and key_events[k]['t']>lock]
    checks={'between_no_diagnostic_exception':not errors,
            'between_nonempty_unique_exact_keys':bool(rows) and len(edges)==len(rows) and edges.keys()==key_events.keys(),
            'between_actual_noise_matches':all(k in key_events and x['constrained']==0 and
                all(abs(x['s'+str(i)]-s)<=1e-12 for i,s in enumerate(expected_for(k))) for k,x in edges.items()),
            'both_pre_and_post_lock_edges_observed':bool(pre) and bool(post),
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
    return {'expected_post_lock_sigmas':expected,'expected_startup_sigmas':startup_walk(name),'n_pre_lock_edges':len(pre),'n_post_lock_edges':len(post),'n_edges':len(rows),'n_constrained':sum(x['constrained'] for x in rows),
            'n_joint_estimates':len(measured),'max_first_update_rot_error_rad':maxrot,
            'max_first_update_trans_error_m':maxtra,
            'covariance_transitions':ev,'exceptions':errors},checks

# All C1 fitting is retrospective analysis of only sensor observations available
# at each cutoff; no control-point truth or fit fed back to the estimator.
import numpy as np
def rotation(q):
    x,y,z,w=np.asarray(q,float)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
def skew(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
def exp3(v):
    th=np.linalg.norm(v);K=skew(v)
    return np.eye(3)+K+.5*K@K if th<1e-8 else np.eye(3)+np.sin(th)/th*K+(1-np.cos(th))/th**2*K@K
def fit_window(rows,alignment,cutoff,seconds):
    # Use normal trusted (raw for R0) and valid causal pairs; raw per-fix diagonal
    # sigmas avoid conflating V1 with geometry. Correlation ignored -> proxy only.
    use=[x for x in rows if cutoff-seconds<=float(x['timestamp'])<=cutoff and float(x['process_t'])<=cutoff
         and int(x['pair_valid']) and (int(x['normal_trusted']) or x['reason']=='raw')]
    available=[x for x in alignment if float(x['report_timestamp'])<=cutoff]
    if len(use)<10 or not available:return {'n':len(use),'available':False}
    al=available[-1]
    p=np.array([[float(x['l'+k]) for k in 'xyz'] for x in use])
    g=np.array([[float(x['g'+k]) for k in 'xyz'] for x in use])
    sig=np.array([[float(x['raw_s'+k]) for k in 'xyz'] for x in use])
    center=p.mean(0);p=p-center
    R0=rotation([float(al[k]) for k in ('qx','qy','qz','qw')])
    R=R0.copy();t=np.array([float(al['t'+k]) for k in 'xyz'])+R@center
    def system(R,t):
        rp=p@R.T;res=g-rp-t
        J=np.stack([np.column_stack((-skew(v),np.eye(3))) for v in rp])
        whiten=res/sig
        # scalar Huber of whitened 3D residual (diagnostic, not new factors)
        weight=np.sqrt(np.minimum(1.,3./np.maximum(np.linalg.norm(whiten,axis=1),1e-12)))
        root=weight[:,None]/sig
        return (J*root[:,:,None]).reshape(-1,6),(res*root).ravel(),res
    initial=g-p@R.T-t
    for _ in range(15):
        A,b,_=system(R,t);dx,_,rank,_=np.linalg.lstsq(A,b,rcond=1e-10)
        if rank<6:break
        R=exp3(dx[:3])@R;t+=dx[3:]
        if np.linalg.norm(dx)<1e-9:break
    A,b,res=system(R,t)
    H=A.T@A;ev=np.linalg.eigvalsh(H);S=H[:3,:3]-H[:3,3:]@np.linalg.pinv(H[3:,3:])@H[3:,:3]
    eig=np.linalg.eigvalsh(S)
    # Marginalize yaw, tx,ty; retain tangent rx,ry,tz at centered LIO pivot.
    i=[0,1,5];j=[2,3,4];K=H[np.ix_(i,i)]-H[np.ix_(i,j)]@np.linalg.pinv(H[np.ix_(j,j)])@H[np.ix_(j,i)]
    rank=int(np.linalg.matrix_rank(A));cov=np.linalg.inv(H) if rank==6 and ev[0]>1e-10 else None
    dR=R@R0.T
    angles=lambda M:np.degrees([np.arctan2(M[2,1],M[2,2]),np.arctan2(-M[2,0],np.hypot(M[2,1],M[2,2])),np.arctan2(M[1,0],M[0,0])]).tolist()
    return {'n':len(use),'available':True,'first_t':float(use[0]['timestamp']),'last_t':float(use[-1]['timestamp']),
        'reference_report_t':float(al['report_timestamp']),'rank':rank,'center_lio_m':center.tolist(),
        'xy_scatter_eigen_m2':np.linalg.eigvalsh(p[:,:2].T@p[:,:2]/len(p)).tolist(),
        'rot_schur_eigen':eig.tolist(),'rx_ry_tz_schur':K.tolist(),'information_eigen':ev.tolist(),
        'formal_cov_proxy':cov.tolist() if cov is not None else None,'delta_rpy_deg':angles(dR),
        'reference_rpy_deg':angles(R0),'fitted_rpy_deg':angles(R),
        'fitted_t_m':(t-R@center).tolist(),'initial_z_rms_m':float(np.sqrt(np.mean(initial[:,2]**2))),
        'fit_z_rms_m':float(np.sqrt(np.mean(res[:,2]**2))),'fit_z_mean_m':float(res[:,2].mean()),
        'fit_3d_rms_m':float(np.sqrt(np.mean(np.sum(res*res,axis=1))))}
def diagnostic(name,d,r,gnss,q,c):
    rows=read_csv(d/'c1_gnss_pairs.csv');al=read_csv(d/'reference_alignment.csv');cov=read_csv(d/'c1_reference_cov.csv')
    assert rows and cov and al
    ts=np.array([float(x['timestamp']) for x in rows])
    c['pairs_unique_ordered']=bool(np.all(np.diff(ts)>0))
    c['pairs_finite_causal']=all(all(math.isfinite(float(v)) for k,v in x.items() if k!='reason') and
        float(x['timestamp'])<=float(x['process_t']) and (not int(x['pair_valid']) or 0<=float(x['lio_age'])<=.2)
        for x in rows)
    c['pair_valid_coverage']=sum(int(x['pair_valid']) for x in rows)>=.98*len(rows)
    submitted={float(x['timestamp']) for x in rows if int(x['submitted'])};probes=[x for x in rows if int(x['probe'])]
    c['submitted_pairs_match_buffered']=submitted==set(gnss)
    c['probe_policy_matches']=all(bool(int(x['probe']))==(name=='D0' and not int(x['first_hold_started']) and not int(x['quality_accept']) and x['reason']=='recovery_window') and
        bool(int(x['submitted']))==(bool(int(x['quality_accept'])) or bool(int(x['probe']))) for x in rows)
    c['probe_sigma_raw']=all(all(float(x['s'+k])==float(x['raw_s'+k]) for k in 'xyz') for x in probes)
    c['pair_quality_matches']=name=='R0' or (set(ts)==set(q) and all(int(x['quality_accept'])==q[float(x['timestamp'])]['accepted'] and x['reason']==q[float(x['timestamp'])]['reason'] for x in rows))
    c['pair_sigma_matches']=name=='R0' or all(not int(x['submitted']) or int(x['probe']) or
        all(float(x['s'+k])==v for k,v in zip('xyz',q[float(x['timestamp'])]['sigma'])) for x in rows)
    mat=np.array([[[float(x[f'c{i}{j}']) for j in range(6)] for i in range(6)] for x in cov])
    c['cov_finite_symmetric']=bool(np.isfinite(mat).all() and np.max(np.abs(mat-mat.transpose(0,2,1)))<1e-8 and np.min(np.diagonal(mat,axis1=1,axis2=2))>=0)
    lookup={(float(x['timestamp']),float(x['report_timestamp'])):x for x in al}
    c['cov_diagonals_match']=all((float(x['timestamp']),float(x['report_timestamp'])) in lookup and all(
        abs(float(x['c'+str(i)*2])-float(lookup[float(x['timestamp']),float(x['report_timestamp'])]['keyframe_cov'+str(i)]))<1e-10 for i in range(6)) for x in cov)
    t0=r['checkpoints'][0]['t']-r['checkpoints'][0]['t_relative_s']
    hold=next(x for x in r['hold_edges'] if x['hold']==1)
    c['probe_before_first_hold']=all(float(x['timestamp'])<hold['time'] for x in probes)
    last=hold['last_trusted'] if hold['last_trusted']>0 else hold['last_submitted']
    cutoffs=sorted(set([t0+t for t in (60,80,90,100,105,108) if t0+t<last]+[last,hold['time']]))
    windows=[{'cutoff_s':cut-t0,'window_s':w,**fit_window(rows,al,cut,w)} for cut in cutoffs for w in (15,30,60)]
    snaps={}
    for t in [60,80,90,100,105,108,110,112,115,120,160,300,500,573]:
        av=[x for x in cov if float(x['report_timestamp'])<=t0+t]
        if av:
            x=av[-1];M=np.array([[float(x[f'c{i}{j}']) for j in range(6)] for i in range(6)])
            sd=np.sqrt(np.maximum(np.diag(M),0));corr=M/np.maximum(np.outer(sd,sd),1e-30)
            snaps[str(t)]={'report_s':float(x['report_timestamp'])-t0,'centered_cov':M.tolist(),'correlation':corr.tolist()}
    return {'pairs':len(rows),'submitted':len(submitted),'probe_count':len(probes),'probe_t_s':[float(x['timestamp'])-t0 for x in probes],
            'window_fits':windows,'centered_cov_snapshots':snaps,'hold_entry_s':hold['time_relative_s'],'last_trusted_or_submitted_s':last-t0}
if __name__=="__main__":
    root=Path(sys.argv[1])
    for name in ids:
        d=root/name
        status=(d/'status.txt').read_text().strip() if (d/'status.txt').exists() else 'missing'
        report['case_status'][name]=status
        if status!='pass':continue
        try:
            m=json.loads((d/'run10_metrics.json').read_text());r,c,f,q=check_one(name,d,m)
            life,lc=summarize(d,r,2.);r['lifecycle']=life;c.update({'c3_'+k:v for k,v in lc.items()})
            lines=(d/'heading_alignment.txt').read_text().splitlines();stamp,yaw,rms,span=map(float,lines[0].split())
            h=[list(map(float,l.split())) for l in lines[1:5]]
            r['heading_initialization']={'timestamp':stamp,'yaw_deg':math.degrees(yaw),'fit_rmse_m':rms,'span_m':span,'translation_m':[x[3] for x in h[:3]]}
            edges,ec=audit_between(d,r,name);r['reference_between']=edges;c.update(ec)
            p=yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters'];a=p['adapter']
            c['params_matches']=a['walk']==startup_walk(name) and a.get('post_lock_walk',a['walk'])==walks[model[name]] and bool(a.get('vertical_weight_enabled'))==vertical_enabled(name) and a.get('c1_diagnostics') is True and bool(a.get('c1_probe_rejected_entry'))==(name=='D0') and a.get('reference_phase_shift_s',0)==0 and a.get('alignment_policy')=='hold'
            c['same_lio_as_C1']=m['lio_sha256']==previous_hash
            c['complete_checkpoints']=m['all']['n']==m['total_checkpoints']==16
            c['coverage']=m['lio_samples']>=.98*m['expected_lio_scans']
            r['c1_diagnostic']=diagnostic(name,d,r,f.get('GNSS_fixed',{}),q,c)
            full[name]=m;report['runs'][name]=r;report['integrity'][name]=c;factors[name]=f;quality[name]=q;parameters[name]=p
            if name in previous:
                old=previous[name];diffs={v:m['all'][v]-old[v] for v in ('rmse_3d','rmse_xy','rmse_z')}
                diffs['mean_nonfixed_z']=m['by_rtk_quality']['nonfixed']['mean_z']-old['mean_nonfixed_z']
                report['reference_repeatability'][name]={'delta_to_C1_m':diffs,'within_2cm_all':all(abs(x)<=.02 for x in diffs.values())}
        except Exception as e:report['runs'][name]={'error':str(e)}
    for a,b in [('R0','V0'),('C0','V0'),('V0','D0')]:
        if a not in full or b not in full:continue
        ar,br=report['runs'][a],report['runs'][b]
        ai,bi=ar['heading_initialization'],br['heading_initialization']
        report['comparisons'][a+'__'+b]={'gnss_buffered':compare(a,b,'GNSS_fixed'),'lio_buffered':compare(a,b,'LioAbsolute'),'quality':compare_quality(a,b),
            'same_hold_schedule':[(e['time_relative_s'],e['hold']) for e in ar['hold_edges']]==[(e['time_relative_s'],e['hold']) for e in br['hold_edges']],
            'yaw_init_delta_deg':bi['yaw_deg']-ai['yaw_deg'],'lock_time_delta_s':bi['timestamp']-ai['timestamp'],'init_translation_delta_m':math.dist(ai['translation_m'],bi['translation_m']),
            'delta_rmse_m':{k:br['all'][k]-ar['all'][k] for k in ('rmse_3d','rmse_xy','rmse_z')},
            'delta_nonfixed_mean_z_m':br['nonfixed']['mean_z']-ar['nonfixed']['mean_z']}
    # Exact parameter isolation for V0->D0 (only diagnostic intervention flag) and C0->V0.
    if 'V0' in parameters:
        import copy
        def common(p):
            p=copy.deepcopy(p)
            for k in ('output_dir','vertical_weight_enabled','allow_phase_vertical_combination','c1_probe_rejected_entry'):p['adapter'].pop(k,None)
            return p
        for k in ('C0','D0'):
            if k in parameters:report['integrity'][k]['same_model_as_V0']=common(parameters[k])==common(parameters['V0'])
    if 'R0' in full and 'V0' in full:
        for k in ('C0','V0','D0'):
            if k in full:report['performance_gates'][k]=performance(full[k],full['R0'],full['V0'])
    report['all_cases_complete']=all(k in full for k in ids)
    report['all_integrity_pass']=report['all_cases_complete'] and all(all(c.values()) for c in report['integrity'].values())
    report['all_references_reproducible']=all(report['reference_repeatability'].get(k,{}).get('within_2cm_all',False) for k in previous)
    report['probe_exercised']=False
    report['diagnostic_only']=True;report['production_promotion']=False;report['cross_sequence_eligible']=False
    (root/'phase_c3c2_replay_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    print(json.dumps({k:report[k] for k in ('case_status','integrity','reference_repeatability','comparisons','all_cases_complete','all_integrity_pass','all_references_reproducible','probe_exercised')},indent=2))
    assert report['all_integrity_pass'],'C2 structural diagnostic failure (not performance rejection)'
