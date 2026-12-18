#!/usr/bin/env python3
"""Audit real applied sigmas and compare each replay against immutable RP1-R/RP2 evidence."""
import csv,json,sys,math
from pathlib import Path
import numpy as np
import yaml
IDS=("P00","P01")
def read(p):return json.loads(Path(p).read_text())
def dump(p,x):Path(p).write_text(json.dumps(x,indent=2,allow_nan=False)+"\n")
def params(d):
    p=yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
    p['adapter'].pop('output_dir',None);p['adapter'].pop('recovery_residual_floor',None)
    return p
def audit(d,enabled):
    Q={float(r['timestamp']):r for r in csv.DictReader((d/'gnss_quality.csv').open())}
    P={float(r['timestamp']):r for r in csv.DictReader((d/'c1_gnss_pairs.csv').open())}
    assert Q and P
    count=0;activated=0;events=[];maxdiff=0.
    for t,r in Q.items():
        if r['reason']=='lio_unavailable':continue
        p=P[t];assert r['reason']==p['reason'] and int(r['accepted'])==int(p['quality_accept']) and int(p['probe'])==0
        raw=np.array([float(p['raw_s'+k]) for k in 'xyz'])
        got=np.array([float(r['sigma_'+k]) for k in 'xyz'])
        actual_pair=np.array([float(p['s'+k]) for k in 'xyz'])
        expected=raw*float(r['sigma_scale']) if int(r['accepted']) else raw.copy()
        prior=expected.copy()
        if int(r['accepted']) and (r['reason']=='soft_recovery' or (enabled and r['reason'] in ('recovered','ramp'))):
            expected=np.maximum(expected,float(r['residual_m'])/3.)
        assert np.isfinite(expected).all() and np.isfinite(got).all() and np.allclose(got,expected,rtol=1e-10,atol=1e-10) and np.allclose(got,actual_pair,rtol=1e-10,atol=1e-10),(d,t,r['reason'],got,expected)
        maxdiff=max(maxdiff,float(np.max(np.abs(got-expected))));count+=1
        if enabled and r['reason'] in ('recovered','ramp') and int(r['accepted']) and np.any(expected>prior+1e-9):
            activated+=1;events.append(dict(t=t,reason=r['reason'],residual_m=float(r['residual_m']),legacy_sigma=prior.tolist(),actual_sigma=got.tolist()))
    assert count>0
    return dict(audited_rows=count,activated_rows=activated,max_sigma_error=maxdiff,activations=events)
def paired(a,b):
    a=np.loadtxt(a,ndmin=2);b=np.loadtxt(b,ndmin=2)
    t=a[(a[:,0]>=b[0,0])&(a[:,0]<=b[-1,0]),0]
    assert len(t)>=.98*len(a)
    e=np.column_stack([np.interp(t,b[:,0],b[:,i])-np.interp(t,a[:,0],a[:,i]) for i in (1,2,3)])
    z=float(np.sqrt(np.mean(np.sum(e**2,axis=1))));assert z<=.02,z
    return z
def comparison(now,old,kind):
    assert params(now/'P00')==params(old/'C01'),"control parameter drift from C01"
    assert params(now/'P01')==params(old/'C01'),"candidate parameter drift beyond one flag"
    a=read(now/'P00/enu_origin.json');b=read(old/'C01/enu_origin.json')
    assert np.allclose(a,b,atol=1e-8,rtol=0)
    return dict(historical_lio_rmse_m=paired(old/'C01/lio_local.tum',now/'P00/lio_local.tum'),paired_lio_rmse_m=paired(now/'P00/lio_local.tum',now/'P01/lio_local.tum'),policy={v:audit(now/v,v=="P01") for v in IDS})
def bound(b,c,tol):return c<=b+tol
def evaluate_campus(seq,prior,b,e):
    m=read(e/'paired_metrics.json');oldm=read(prior/'run13e2c/paired_metrics.json')
    assert m['all_integrity_pass'] and m['reference_supported']
    assert (m['common_ref_n'],m['common_fixed_n'])==(oldm['common_ref_n'],oldm['common_fixed_n'])
    a=np.loadtxt(prior/'run13e2c/C01_common_errors.csv',delimiter=',',skiprows=1)
    z=np.loadtxt(e/'P00_common_errors.csv',delimiter=',',skiprows=1)
    assert a.shape==z.shape and np.array_equal(a[:,0],z[:,0]) and np.allclose(a[:,4:7],z[:,4:7],rtol=0,atol=1e-7)
    x=comparison(b,prior/'run13b','msn')
    cases={}
    for v in IDS:
        d=m['variants'][v]
        cases[v]={**d['common_reference'],"peak_world_step_m":d['global_jump']['max_m'],"local_step_max_m":d['local_odom_jump']['max_m']}
    hp=oldm['variants']['C01']
    old={**hp['common_reference'],"peak_world_step_m":hp['global_jump']['max_m']}
    q=read(e/'quality_recovery_report.json');oldq=read(prior/'run13e2c/quality_recovery_report.json')['C01']
    gaps=[]
    for g,h in zip(q['P00']['recovery_intervals'],q['P01']['recovery_intervals']):
        assert (g['last_fixed_s'],g['next_fixed_s'])==(h['last_fixed_s'],h['next_fixed_s'])
        ga=next((a for a in m['gaps'] if abs(a['start_s']-g['last_fixed_s'])<.001),None)
        assert g['gnss_factors_inside_gap']==h['gnss_factors_inside_gap']==0
        availability=all(g[k] is None or (h[k] is not None and h[k]<=g[k]+2.) for k in ('first_submitted_delay_s','first_trusted_delay_s','hold_exit_delay_s'))
        gaps.append(dict(duration_s=g['interfix_s'],start_s=g['last_fixed_s'],end_s=g['next_fixed_s'],control=g,candidate=h,reference_metrics=ga,return_not_worse=availability))
    assert len(gaps)==len(q['P00']['recovery_intervals'])==len(q['P01']['recovery_intervals'])
    x.update(sequence=seq,reference_scope="conditional ENU antenna",cases=cases,prior_control=old,gaps=gaps,prior_recovery=oldq['recovery_intervals'])
    return x
def evaluate_rtk(seq,prior,b):
    p=read(b/'factorial_metrics.json');oldp=read(prior/'factorial_metrics.json')
    assert p['all_integrity_pass']
    x=comparison(b,prior,'rtk')
    def m(a):
        return {**a['all'], "peak_correction_m":a['correction']['position_m']['max'],"peak_world_step_m":a['world_step']['max_m']}
    cases={v:m(p['variants'][v]) for v in IDS};old=m(oldp['variants']['C01'])
    gaps=[]
    for g,h in zip(p['variants']['P00']['gaps_min_5s'],p['variants']['P01']['gaps_min_5s']):
        assert (g['start_s'],g['end_s'])==(h['start_s'],h['end_s'])
        availability=all(g['recovery_quality'][k] is None or (h['recovery_quality'][k] is not None and h['recovery_quality'][k]<=g['recovery_quality'][k]+.5) for k in ('first_submit_delay_s','first_trusted_delay_s'))
        gaps.append(dict(start_s=g['start_s'],end_s=g['end_s'],duration_s=g['duration_s'],control=g,candidate=h,return_not_worse=availability))
    assert len(gaps)==len(p['variants']['P00']['gaps_min_5s'])==len(p['variants']['P01']['gaps_min_5s'])
    x.update(sequence=seq,reference_scope="RTK-SLAM surveyed control points",cases=cases,prior_control=old,gaps=gaps)
    return x
if __name__=='__main__':
    mode=sys.argv[1];seq=sys.argv[2];prior,b,e=map(Path,sys.argv[3:6])
    r=evaluate_campus(seq,prior,b,e) if mode=='campus' else evaluate_rtk(seq,prior,b)
    # Exact input, paired front end and prior C01 parameter parity are integrity.
    # Control numerical reproduction is a separate gate, independently of improvement.
    old,c,p=r['prior_control'],r['cases']['P00'],r['cases']['P01']
    peak='peak_correction_m' if mode=='rtk' else 'peak_world_step_m'
    r['control_reproduction']={k:abs(c[k]-old[k])<=tol for k,tol in [('rmse_3d',.03),('rmse_z',.03),(peak,.05)]}
    r['screening']={k:bound(c[k],p[k],max(.05,.1*c[k])) for k in ('rmse_3d','rmse_z',peak)}
    # Report post-return accuracy tradeoffs, not a lower step obtained by delayed recovery.
    post=[]
    for g in r['gaps']:
        if mode=='campus' and g['reference_metrics']:
            z=g['reference_metrics']['variants'];a=z['P00']['post_return_10s'];b=z['P01']['post_return_10s']
            if a['n'] and b['n']:post.append(dict(duration_s=g['duration_s'],control=a['rmse_3d'],candidate=b['rmse_3d'],pass_nonregression=bound(a['rmse_3d'],b['rmse_3d'],max(.05,.1*a['rmse_3d']))))
    r['post_return_accuracy']=post
    r['screening']['availability']=all(g['return_not_worse'] for g in r['gaps'])
    r['screening']['post_return_accuracy']=all(z['pass_nonregression'] for z in post) if mode=='campus' else None
    if mode=='rtk':
        r['screening']['gap_checkpoint_accuracy']=all(
            bound(g['control']['checkpoints'][k],g['candidate']['checkpoints'][k],max(.03,.1*g['control']['checkpoints'][k]))
            for g in r['gaps'] if g['control']['checkpoints']['n'] and g['candidate']['checkpoints']['n'] for k in ('rmse_3d','rmse_z'))
    r['screening']['mechanism_exercised']=r['policy']['P01']['activated_rows']>0 if seq.startswith(('07_','stadtgarten')) else None
    r['meaningful_peak_reduction']=c[peak]-p[peak]>=max(.05,.20*c[peak])
    r['control_reproduction_pass']=all(r['control_reproduction'].values())
    r['integrity_pass']=True;r['production_promotion_gate']=False
    dump(e/'rp3_result.json',r)
    print(json.dumps({k:r[k] for k in ('sequence','cases','prior_control','control_reproduction','screening','meaningful_peak_reduction','control_reproduction_pass')},indent=2))
