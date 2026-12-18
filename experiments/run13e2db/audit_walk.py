#!/usr/bin/env python3
"""Audit actual optimized reference edges, not requested YAML noise alone."""
import csv, hashlib, json, math, sys
from collections import Counter
from pathlib import Path
import numpy as np
import yaml

IDS=('D00','D10','D20','D30')
PAST={'D00':'C00','D10':'C10'}
PREVIOUS_LIO='2b250ed0f31f17e77f91ec660f6e40cd6a455ce961acd04983996909393063d3'

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def get_params(d):
    return yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']

def close(a,b):
    return np.allclose(a,b,rtol=1e-7,atol=1e-13)

def unique(d,k,v):
    assert k not in d,('duplicate diagnostic',k)
    d[k]=v

def parse(path):
    edges={}; cov={}; axes={}
    for line in path.open(errors='replace'):
        if 'HF_C3B_DIAG_EXCEPTION,' in line:
            raise ValueError('C3B/E2D factor diagnostic exception')
        for tag in ('HF_C3B_BETWEEN,','HF_E2D_EDGE_COV,','HF_E2D_WALK_AXIS,'):
            if tag not in line:continue
            a=line.strip().split(tag,1)[1].split(',')
            if tag=='HF_C3B_BETWEEN,':
                assert len(a)==20,a
                unique(edges,tuple(map(int,a[:3])),dict(constrained=int(a[3]),both=int(a[13]),error=np.array(list(map(float,a[14:]))),displacement=list(map(float,a[10:13]))))
            elif tag=='HF_E2D_EDGE_COV,':
                assert len(a)==41,a
                unique(cov,tuple(map(int,a[:3])),dict(both=int(a[3]),C=np.array(list(map(float,a[4:40]))).reshape(6,6),white2=float(a[40])))
            else:
                assert len(a)==7,a
                unique(axes,tuple(map(int,a[:2])),np.array(list(map(float,a[2:]))))
    return edges,cov,axes

def check_edge(C,e,white2,s,u):
    expected=np.diag(s*s)
    if u is not None:
        expected[:3,:3]=s[0]**2*np.eye(3)+(s[2]**2-s[0]**2)*np.outer(u,u)
    assert np.isfinite(C).all() and np.isfinite(e).all() and math.isfinite(white2)
    assert close(C,C.T), 'covariance not symmetric'
    ev=np.linalg.eigvalsh(C)
    assert ev.min()>0 and close(ev,np.sort(s*s)),('covariance eigenvalues',ev)
    assert close(C,expected),('actual covariance differs from expected',C,expected)
    reconstructed=float(e@np.linalg.solve(C,e))
    assert math.isclose(reconstructed,white2,rel_tol=1e-5,abs_tol=1e-10),('whitened residual',reconstructed,white2)
    return float(np.max(np.abs(C-expected))),float(abs(reconstructed-white2)),ev

def lifecycle(d):
    with (d/'anchor_events.csv').open() as f:
        rows=list(csv.DictReader(f))
    transitions=[dict(event=r['event'],timestamp=float(r['timestamp'])) for r in rows if r['event'] in ('hold_only','recovered')]
    assert transitions and transitions[0]['event']=='hold_only'
    assert all(a['timestamp']<b['timestamp'] and a['event']!=b['event'] for a,b in zip(transitions,transitions[1:])),transitions
    return dict(events=dict(Counter(r['event'] for r in rows)),transitions=transitions)

def stats(d):
    p=get_params(d)['adapter'];s=np.array(p['walk'],float)
    assert np.array_equal(s,np.array(p['post_lock_walk']))
    assert s[0]==s[1] and s[2]==.01 and np.all(s>0)
    model=p['reference_walk_rotation_model']
    assert model in ('local_diagonal','gravity_aligned')
    gravity=model=='gravity_aligned'
    edges,cov,axes=parse(d/'hf.log')
    assert edges and all(not e['constrained'] for e in edges.values()),'no edges or unexpected constrained edge'
    assert set(edges)==set(cov),'actual edge/covariance logs differ'
    pairs={k[1:] for k in edges}
    assert len(pairs)==len(edges),'nonunique key pairs'
    assert (set(axes)==pairs if gravity else not axes),'axis/edge key mismatch or unexpected gravity model'
    results=[]
    for k,a in edges.items():
        b=cov[k]; assert a['both']==b['both']==1,('missing posterior pair',k)
        u=None;tilt=0.;ratio=1.
        if gravity:
            axis=axes[k[1:]]
            assert np.isfinite(axis).all() and close(axis[3:],s[[0,2]])
            u=axis[:3]
            assert abs(np.linalg.norm(u)-1.)<1e-10
            tilt=float(np.degrees(np.arctan2(np.linalg.norm(u[:2]),u[2])))
            # Same nominal world-yaw perturbation evaluated by local diagonal model vs gravity model.
            ratio=float(s[2]**2*np.sum(u*u/(s[:3]*s[:3])))
        ce,we,ev=check_edge(b['C'],a['error'],b['white2'],s,u)
        results.append(dict(update=k[0],keys=list(k[1:]),world_gravity_axis_local=None if u is None else u.tolist(),
          nominal_inclination_deg=tilt,world_yaw_cost_local_over_gravity=ratio,actual_covariance=b['C'].tolist(),
          eigenvalues=ev.tolist(),covariance_max_abs_error=ce,whitened_squared_residual=b['white2'],
          whitened_squared_error=we,unwhitened_residual=a['error'].tolist(),centering_translation_m=a['displacement']))
    maxoff=max(float(np.max(np.abs(np.asarray(r['actual_covariance'])[:3,:3]-np.diag(np.diag(np.asarray(r['actual_covariance'])[:3,:3]))))) for r in results)
    if gravity:
        assert maxoff>1e-12,'no observable off-diagonal covariance: cannot establish gravity-path activation'
    else:
        assert maxoff<1e-13
    return dict(model=model,walk=s.tolist(),n_edges=len(results),n_axes=len(axes),max_rot_offdiag_rad2=maxoff,
      max_covariance_abs_error=max(r['covariance_max_abs_error'] for r in results),
      max_whitened_squared_error=max(r['whitened_squared_error'] for r in results),
      max_nominal_inclination_deg=max(r['nominal_inclination_deg'] for r in results),
      max_world_yaw_cost_local_over_gravity=max(r['world_yaw_cost_local_over_gravity'] for r in results),
      lifecycle=lifecycle(d),edges=results)

def regression(d,past):
    p=get_params(d);q=get_params(past)
    for x in (p,q):
        x['adapter'].pop('output_dir',None);x['adapter'].pop('reference_walk_rotation_model',None)
    parameters_equal=p==q
    a=np.loadtxt(d/'lio_local.tum',ndmin=2); b=np.loadtxt(past/'lio_local.tum',ndmin=2)
    t=b[(b[:,0]>=a[0,0])&(b[:,0]<=a[-1,0]),0]
    e=np.column_stack([np.interp(t,a[:,0],a[:,i])-np.interp(t,b[:,0],b[:,i]) for i in (1,2,3)])
    paired=float(np.sqrt(np.mean(np.sum(e*e,axis=1))))
    m=json.loads((d/'run10_metrics.json').read_text());n=json.loads((past/'run10_metrics.json').read_text())
    diff={k:float(m['all'][k]-n['all'][k]) for k in ('rmse_3d','rmse_xy','rmse_z')}
    old_edges,_,_=parse(past/'hf.log')
    edges,_,_=parse(d/'hf.log')
    old_pairs={k[1:] for k in old_edges};new_pairs={k[1:] for k in edges}
    life_equal=lifecycle(d)==lifecycle(past)
    world_diff=float(m['world_step']['max_m']-n['world_step']['max_m'])
    old_lio=digest(past/'lio_local.tum')
    assert old_lio==PREVIOUS_LIO,'wrong historical baseline'
    result=dict(parameters_equal=parameters_equal,baseline_lio_sha256=old_lio,
        exact_historical_lio=digest(d/'lio_local.tum')==old_lio,paired_lio_rmse_m=paired,
        historical_lio_coverage=len(t)/len(b),control_rmse_delta_m=diff,world_max_step_delta_m=world_diff,
        lifecycle_equal=life_equal,old_edges=len(old_edges),current_edges=len(edges),same_reference_key_pairs=old_pairs==new_pairs)
    # Additional regression guard; no thresholds relaxed in inherited integrity checks.
    result['pass']=bool(parameters_equal and len(t)>=.98*len(b) and paired<=.02 and
        max(map(abs,diff.values()))<=.02 and abs(world_diff)<=.05 and life_equal and old_pairs==new_pairs and len(edges)==len(old_edges)==36)
    return result

def main(root,past):
    data={}
    for v in IDS:
        try:
            r=stats(root/v)
            if v in PAST:r['historical_regression']=regression(root/v,past/PAST[v])
            r['pass']=r.get('historical_regression',{}).get('pass',True)
        except (AssertionError,ValueError,OSError,KeyError,TypeError,np.linalg.LinAlgError) as e:
            r=dict(error=str(e),pass_=False);r['pass']=False
        data[v]=r
    hashes={v:digest(root/v/'lio_local.tum') if (root/v/'lio_local.tum').is_file() else None for v in IDS}
    exact_lio=all(hashes.values()) and len(set(hashes.values()))==1
    # For opt-in variants report any lifecycle changes as outcomes, not hidden exclusion criteria.
    out=dict(variants=data,lio_sha256=hashes,exact_paired_lio=bool(exact_lio),
        historical_lio_sha256=PREVIOUS_LIO,all_pass=bool(exact_lio and all(r['pass'] for r in data.values())))
    (root/'gravity_walk_audit.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print(json.dumps({**out,'variants':{v:{k:x for k,x in r.items() if k!='edges'} for v,r in data.items()}},indent=2,allow_nan=False))
    assert out['all_pass'],'E2D-B gravity walk / historical regression / exact LIO audit failed'

def selftest():
    s=np.array([.0001,.0001,.01,.03,.03,.05]); u=np.array([.1,.2,math.sqrt(.95)])
    e=np.array([.00003,-.00001,.001,.002,.003,.004])
    D=np.diag(s*s); C=D.copy(); C[:3,:3]=s[0]**2*np.eye(3)+(s[2]**2-s[0]**2)*np.outer(u,u)
    for c,axis in ((D,None),(C,u)):
        check_edge(c,e,float(e@np.linalg.solve(c,e)),s,axis)
    for c,axis,w in ((D,u,float(e@np.linalg.solve(D,e))), (C,u,1.e6)):
        try:
            check_edge(c,e,w,s,axis)
        except AssertionError:pass
        else:raise AssertionError('incorrect covariance/residual passed')
    print('E2D actual edge covariance/whitening audit selftest PASS')

if __name__=='__main__':
    if sys.argv[1]=='selftest':selftest()
    else:main(Path(sys.argv[1]),Path(sys.argv[2]))
