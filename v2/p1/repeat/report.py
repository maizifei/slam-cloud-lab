#!/usr/bin/env python3
"""Same-binary repeatability report, including actual association state times and earliest divergence."""
import argparse,collections,csv,hashlib,itertools,json,math,sys
from pathlib import Path
import numpy as np
import yaml
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from compare import readcsv,keyed,jaccard,distribution,trajectory
from validate import request

def load(p):return json.loads(p.read_text())
def fsha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def save(p,x):
    p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def finite(x):
    x=float(x)
    return x if math.isfinite(x) else None
def params(p):
    d=yaml.safe_load((p/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']
    d['adapter'].pop('output_dir')
    return d
def binary(p):
    d={}
    for line in (p/'binary-sha256.txt').read_text().splitlines():
        h,n=line.split(None,1);key=Path(n.strip()).name
        assert key not in d and len(h)==64
        d[key]=h
    assert {'rtk_hf_estimator','super_lio_node'}<=set(d),d
    return d
def relative_delta(a,b):return abs(a-b)/max(abs(a),1e-9)

def factor_trace(path,dataset):
    """Record submitted/actual factor status, selected *state timestamp*, not an internal GTSAM integer key."""
    selected={'msn-de':{'LioAbsolute','GNSS_fixed'},'i2nav-robot':{'LioAbsolute','OEM7_position'}}[dataset]
    rows=[];raw=[]
    with path.open(errors='replace') as f:
        for line in f:
            if 'HF_DIAG_FACTOR,' in line:
                x=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
                if len(x)<3 or x[0] not in selected:continue
                name,t,status=x[:3];assert status in ('buffered','association_rejected','buffer_rejected'),x
                assert len(x)==5,x
                key=finite(x[3]);dt=finite(x[4])
                # The legacy instrumentation logs association/buffer rejection with nan key/delta.
                if status=='buffered':assert key is not None and dt is not None,x
                rows.append((name,float(t),status,key,dt))
            elif 'HF_E2BR_ASSOC,' in line:
                x=line.split('HF_E2BR_ASSOC,',1)[1].strip().split(',')
                if len(x)!=6 or x[0] not in selected:continue
                name,t,key,dt,g,ok=x
                raw.append((name,float(t),int(ok),finite(key),finite(dt),float(g)))
    assert rows,'no actual buffered factor trace'
    # Compare by factor type and timestamp; if duplicate factor epochs exist, retain occurrence.
    def keyed_occ(rows):
        d={};counts=collections.Counter()
        for x in rows:
            k=(x[0],round(x[1]*1_000_000))
            z=counts[k];counts[k]+=1;d[(*k,z)]=x
        return d
    counts=dict(collections.Counter(f'{r[0]}:{r[2]}' for r in rows))
    assert all(counts.get(f'{n}:buffered',0)>0 for n in selected),counts
    if dataset=='msn-de':
        assert raw,'missing strict native association trace'
        raw_bad=sum(not (r[2]==1 and r[4] is not None and abs(r[4])<=.025000001 and r[5]==.025) for r in raw)
    else:raw_bad=None
    return rows,keyed_occ(rows),counts,raw_bad

def factor_compare(a,b,dataset,t0):
    x,X,xc,xb=factor_trace(a/'hf.log',dataset)
    y,Y,yc,yb=factor_trace(b/'hf.log',dataset)
    common=sorted(set(X)&set(Y),key=lambda k:(k[1],k[0],k[2]))
    assert common
    stat=[k for k in common if X[k][2]!=Y[k][2]]
    both=[k for k in common if X[k][2]==Y[k][2]=='buffered']
    assert both
    keydiff=[k for k in both if abs(X[k][3]-Y[k][3])>1e-6]
    dt=np.array([abs(X[k][4]-Y[k][4]) for k in both])
    order=lambda rows:[(r[0],round(r[1]*1e6),r[2]) for r in rows]
    sig=lambda rows:hashlib.sha256(json.dumps(order(rows),separators=(',',':')).encode()).hexdigest()
    def first(keys):
        if not keys:return None
        k=keys[0];return {'factor':k[0],'relative_s':k[1]/1e6-t0,'a':X[k][2:],'b':Y[k][2:]}
    bad=lambda c:sum(n for k,n in c.items() if not k.endswith(':buffered'))
    maxdt=lambda rows:max(abs(q[4]) for q in rows if q[2]=='buffered')
    return {'a_counts':xc,'b_counts':yc,'actual_factor_epoch_jaccard':jaccard(X,Y),
        'status_differing':len(stat),'matched_buffered':len(both),'state_time_differing_gt_1us':len(keydiff),
        'first_status_difference':first(stat),'first_key_time_difference':first(keydiff),
        'association_dt_abs_difference_s':distribution(dt),'a_max_abs_dt_s':maxdt(x),'b_max_abs_dt_s':maxdt(y),
        'ordered_factor_status_sha256':[sig(x),sig(y)],'ordered_factor_status_equal':order(x)==order(y),
        'a_raw_association_rejects':xb,'b_raw_association_rejects':yb,'a_rejects':bad(xc),'b_rejects':bad(yc),
        'factor_association_gate':(bad(xc)==bad(yc)==0 and xb==yb==0 if dataset=='msn-de' else abs(bad(xc)-bad(yc))<=2 and bad(xc)/len(x)<=.01 and bad(yc)/len(y)<=.01),
        'key_time_scope':'Associated state timestamp logged by HF; not optimizer key ID or optimizer update order.'}

def earliest_trajectory(a,b,name,t0):
    X,Y=[np.loadtxt(p/name,ndmin=2) for p in (a,b)]
    i=np.searchsorted(Y[:,0],X[:,0]);valid=i<len(Y);i=i[valid];z=X[valid]
    good=np.abs(Y[i,0]-z[:,0])<1e-5
    t=z[good,0];u=z[good];v=Y[i[good]]
    assert len(t)>10
    d=np.linalg.norm(u[:,1:4]-v[:,1:4],axis=1)
    first=lambda tol:float(t[np.flatnonzero(d>tol)[0]]-t0) if np.any(d>tol) else None
    uq=u[:,4:8]/np.linalg.norm(u[:,4:8],axis=1,keepdims=True)
    vq=v[:,4:8]/np.linalg.norm(v[:,4:8],axis=1,keepdims=True)
    angle=np.degrees(2*np.arccos(np.clip(np.abs(np.sum(uq*vq,axis=1)),0,1)))
    return {'matched_exact_time':len(t),'first_over_10um_relative_s':first(1e-5),'first_over_1cm_relative_s':first(.01),
            'peak_before_first_gate_m':float(np.max(d[t<t0])) if np.any(t<t0) else None,
            'rotation_delta_deg':distribution(angle)}

def pair(a,b,dataset,lim,candidate=False,profile=None):
    result={'a':a.name,'b':b.name,'shared_candidate':candidate};checks={}
    pa,pb=params(a),params(b)
    if candidate:
        checks['explicit_profile']=pb['adapter'].pop('gnss_gate_profile',None)==profile and 'gnss_gate_profile' not in pa['adapter']
    else:checks['explicit_profile']='gnss_gate_profile' not in pa['adapter'] and 'gnss_gate_profile' not in pb['adapter']
    checks['effective_config_equal']=pa==pb and pa['adapter']['gnss_quality_mode']=='recovery'
    ba,bb=binary(a),binary(b)
    checks['binary_control']=(all(ba[k]==bb[k] for k in ba if k!='rtk_hf_estimator') and ba.keys()==bb.keys() and ba['rtk_hf_estimator']!=bb['rtk_hf_estimator']) if candidate else ba==bb
    result['binary_hashes']={'a':ba,'b':bb}
    qa,qb=[keyed(readcsv(p/'gnss_quality.csv')) for p in (a,b)]
    common=sorted(set(qa)&set(qb));assert common
    t0=common[0]/1000
    same=sum(all(qa[k][s]==qb[k][s] for s in ('accepted','reason','state')) for k in common)/len(common)
    sig=[]
    for k in common:
        if qa[k]['accepted']!='1' or qb[k]['accepted']!='1':continue
        for c in ('sigma_x','sigma_y','sigma_z'):
            u,v=float(qa[k][c]),float(qb[k][c]);assert math.isfinite(u) and math.isfinite(v) and u>0 and v>0
            sig.append(relative_delta(u,v))
    assert sig
    fields={}
    for c,tol in {'accepted':0,'reason':0,'state':0,'residual_m':1e-6,'nis_proxy':1e-5,'cov_age_s':1e-6,'lio_age_s':1e-6,'sigma_scale':1e-9,'sigma_x':1e-6,'sigma_y':1e-6,'sigma_z':1e-6,'bridge_error_m':1e-6}.items():
        if c not in qa[common[0]]:continue
        def diff(k):
            x,y=qa[k][c],qb[k][c]
            if x==y:return False
            try:u,v=float(x),float(y);return not(math.isfinite(u) and math.isfinite(v) and abs(u-v)<=tol)
            except ValueError:return True
        d=[k for k in common if diff(k)]
        fields[c]={'different_epochs':len(d),'first_relative_s':d[0]/1000-t0 if d else None,
                   'a_first':qa[d[0]][c] if d else None,'b_first':qb[d[0]][c] if d else None}
    result['quality']={'epochs':[len(qa),len(qb)],'common_epochs':len(common),'epoch_jaccard':jaccard(qa,qb),
      'decision_agreement':same,'sigma_relative':distribution(np.asarray(sig)),'first_gate_utc':t0,'first_differences':fields}
    checks['gate_epochs']=result['quality']['epoch_jaccard']>=lim['min_gate_epoch_jaccard']
    checks['decisions']=same>=lim['min_decision_agreement']
    checks['sigma']=result['quality']['sigma_relative']['p95']<=lim['max_sigma_relative_p95']
    ev=[keyed(r for r in readcsv(p/'events.csv') if r['event']=='gnss_submitted') for p in (a,b)]
    assert all(ev)
    result['submitted']={'epochs':[len(x) for x in ev],'jaccard':jaccard(*ev)}
    checks['submitted']=result['submitted']['jaccard']>=lim['min_submitted_epoch_jaccard']
    result['association']=factor_compare(a,b,dataset,t0)
    checks['association']=result['association']['factor_association_gate'] and result['association']['actual_factor_epoch_jaccard']>=lim['min_submitted_epoch_jaccard']
    names=('lio_local.tum','hf_local.tum','traj_online.txt')
    result['trajectory']={n:{**trajectory(a/n,b/n),**earliest_trajectory(a,b,n,t0)} for n in names}
    for n in names:result['trajectory'][n]['byte_identical']=fsha(a/n)==fsha(b/n)
    g=result['trajectory']['traj_online.txt']
    checks['overlap']=all(r['overlap']>=lim['min_trajectory_overlap'] for r in result['trajectory'].values())
    checks['global_delta']=g['rms']<=lim['max_global_delta_rms_m'] and g['p95']<=lim['max_global_delta_p95_m'] and g['peak']<=lim['max_global_delta_peak_m']
    if dataset=='i2nav-robot':
        runtime=[load(p/'runtime.json') for p in (a,b)]
        checks['runtime_contract']=all(r['mode']=='full' and r['rate']==1 and r['variant']=='recovery' for r in runtime)
        checks['runtime_gates']=all(all(load(p/'gates.json').values()) for p in (a,b))
    result['checks']=checks;result['pass']=all(checks.values())
    return result

def main(root,dataset,phase):
    r=request(root/'resolved-plan.json')
    cfg=next(x for x in r['replays'] if x['dataset']==dataset)
    repeats=[root/f'r{i+1}' for i in range(cfg['legacy_repeats'])]
    limit=r['compatibility_limits']
    result={'experiment_id':r['experiment_id'],'dataset':dataset,'protocol':cfg,'limits':limit,'phase':phase,'promotion':False}
    try:
        checks={}
        if dataset=='msn-de':checks['exact_sensor_delivery']=load(root/'sensor_delivery_audit.json')['all_pass']
        result['legacy_pairs']=[pair(a,b,dataset,limit) for a,b in itertools.combinations(repeats,2)]
        result['repeatability_pass']=all(checks.values()) and all(p['pass'] for p in result['legacy_pairs'])
        result['integrity_checks']=checks
        if phase=='candidate':
            assert result['repeatability_pass'],'candidate may only run after baseline 1x repeatability passes'
            result['candidate_pairs']=[pair(a,root/'candidate',dataset,limit,True,cfg['profile']) for a in repeats]
            result['candidate_compatibility_pass']=all(p['pass'] for p in result['candidate_pairs'])
        else:result['candidate_compatibility_pass']=None
    except Exception as e:
        result['error']=f'{type(e).__name__}: {e}'
    save(root/'repeatability.json',result);print(json.dumps(result,indent=2,allow_nan=False))
    # A scientifically negative result is a valid diagnostic, but incomplete evidence fails.
    return 2 if 'error' in result else 0
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('dataset',choices=('msn-de','i2nav-robot'));p.add_argument('--phase',choices=('baseline','candidate'),default='baseline');a=p.parse_args()
    sys.exit(main(a.root,a.dataset,a.phase))
