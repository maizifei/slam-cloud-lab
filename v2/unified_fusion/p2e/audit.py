#!/usr/bin/env python3
"""P2-E actual native scorer, input lease, and motion-compensated diagnostics."""
import collections,hashlib,json,math,os,sqlite3,struct,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'p2c2b'))
import report as prior
import report_r1 as rtkr1
import input_receipt as i2input
ROOT=Path('evidence'); N=ROOT/'native'; VIEW=Path('runner-input')
LOCK=json.loads((HERE/'regression-lock.json').read_text())
def read(p):return json.loads(Path(p).read_text())
def sha(p):return prior.sha(Path(p))
def write(p,q):Path(p).write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def row(ds,seq):return next(c for c in LOCK['cases'] if c['dataset']==ds and c['sequence']==seq)
def runtime(a):
    a=read(a);b=read(HERE/'r2-runtime-binaries.json')
    if os.environ.get('P2E_STARTUP_CANDIDATE')=='1':
        c=read(ROOT/'candidate-build/runtime-binaries.json')
        return a==c and a['executables']['super_lio_node']==b['executables']['super_lio_node'] and a['executables']['rtk_hf_estimator']!=b['executables']['rtk_hf_estimator'] and a['linked_objects']==b['linked_objects'] and len(a['linked_objects'])==147
    return a['executables']==b['executables'] and a['linked_objects']==b['linked_objects'] and len(a['linked_objects'])==147
def fingerprint():
    m=read(VIEW/'input-manifest.json');f=next(k for k in m['files'] if k.startswith('sensors/') and k.endswith('.db3'));rtkr1.DB=f
    return rtkr1.canonical_fingerprint()
def input_admission(ds,seq):
    if seq=='construction_seq1':rtkr1.history_admission(ds)
    elif seq=='06_1128_outdoor_campus':prior.checked_baseline(ds);prior.input_identity()
    else:
        assert seq=='07_1128_outdoor_campus'
        r=read(HERE.parents[1]/'benchmark_pair/c3/msn-source-lock.json')['cases'][seq]
        m=read(N/'input-manifest.json');f=next(k for k in m['files'] if k.endswith('.db3'))
        assert sha(VIEW/f)==r['db_sha256'] and sha(VIEW/'sensors/metadata.yaml')==r['metadata_sha256'],'Campus07 locked normalized DB and metadata'
        assert {t[0]:t[2] for t in r['topics']}=={k:v['count'] for k,v in m['topic_inventory'].items()}
        assert read(N/'cache-receipt.json')['verified_payload'] and read(N/'cache-receipt.json')['reference_excluded']
    q=fingerprint();write(ROOT/'input-before.json',q)
def after_input():
    m=read(VIEW/'input-manifest.json')
    assert all(sha(VIEW/f)==h for f,h in m['files'].items())
    return True
def metrics(ds,seq,m):
    c=row(ds,seq)
    checks=[]
    for label,v in c['metrics'].items():
        arm,metric=label.split('_',1);val=m[arm][metric]
        checks.append(dict(arm=arm,metric=metric,value=val,baseline=v['baseline'],tolerance=v['tolerance'],pass_metric=abs(val-v['baseline'])<=v['tolerance']))
    count=all(m[a]['n']==c['counts'][a][1] for a in ('lio','hf'))
    return dict(checks=checks,exact_sample_count=count,passed=count and all(x['pass_metric'] for x in checks))
def trajectory(path):
    a=np.loadtxt(path,ndmin=2);assert a.shape[1]>=4 and len(a)>10 and np.isfinite(a).all() and np.all(np.diff(a[:,0])>0),str(path)
    return a[:,:4]
def dist(v,t):
    i=int(np.argmax(v));return dict(samples=len(v),max_m=float(v[i]),max_time_s=float(t[i]),p95_m=float(np.percentile(v,95)),p99_m=float(np.percentile(v,99)),rms_m=float(np.sqrt(np.mean(v*v))))
def continuity(lio,hf):
    l,h=trajectory(lio),trajectory(hf)
    x=h[(h[:,0]>=l[0,0])&(h[:,0]<=l[-1,0])]
    assert len(x)>10
    t=x[:,0];j=np.searchsorted(l[:,0],t,side='right').clip(1,len(l)-1)
    support=(l[j,0]-l[j-1,0])<=.25
    y=np.stack([np.interp(t,l[:,0],l[:,i]) for i in (1,2,3)],axis=1)
    X=np.diff(x[:,1:4],axis=0);Y=np.diff(y,axis=0);valid=support[1:]&support[:-1]&(np.diff(t)<=.25)
    assert valid.sum()>10
    u,_,vt=np.linalg.svd(Y[valid].T@X[valid]);D=np.eye(3);D[-1,-1]=np.linalg.det(u@vt);R=u@D@vt
    result=dict(motion_compensated_step=dist(np.linalg.norm(X[valid]-Y[valid]@R,axis=1),t[1:][valid]),overlap_samples=len(x),eligible_steps=int(valid.sum()),all_steps=len(valid),rotation_fit='global motion increment fit, diagnostic only; not independent truth',displacement={})
    for lag in (1.,10.):
        k=np.searchsorted(t,t+lag);i=np.arange(len(t));v=(k<len(t));k=k[v];i=i[v]
        good=(np.abs(t[k]-t[i]-lag)<=.11)&support[k]&support[i];k=k[good];i=i[good]
        if len(k):result['displacement'][str(lag)]=dist(np.linalg.norm(x[k,1:4]-x[i,1:4]-(y[k]-y[i])@R,axis=1),t[k])
    return result
def recovery_context(p,t):
    import csv
    out={}
    for f in ('gnss_quality.csv','hold_decisions.csv','events.csv','anchor_events.csv'):
        path=p/f
        if path.is_file():
            with path.open() as h:out[f]=[r for r in csv.DictReader(h) if abs(float(r['timestamp'])-t)<=1.]
    return out
def native(ds,seq):
    q=dict(stage='P2-E-A-R1',dataset=ds,sequence=seq,checks={},errors={},promotion=False);checks=q['checks']
    def gate(k,fn):
        try: checks[k]=bool(fn())
        except Exception as e:checks[k]=False;q['errors'][k]=f'{type(e).__name__}: {e}'
    def native_exec():
        r=read(N/'execution-receipt.json');a=read(N/'association_audit.json');d=read(N/'sensor_delivery_audit.json')
        q['association']=a;q['callbacks']=d
        return r['dataset']==ds and r['sequence']==seq and all(r[k] for k in ('replay_pass','evaluation_pass','exact_callbacks','association_pass','heading_locked')) and all(v['pass_exact'] for v in d['variants']['C00'].values()) and a['state_every_n']==4 and a['delay_s']==.08 and not a['rejected'] and not a['buffered_outside_25ms']
    def factor():
        a,epochs,actual=prior.factors(N);q['strict_factors']=a
        # Include compact deterministic factor receipts for repeatability.
        write(N/'factor-epochs.json',sorted([(list(k),v) for k,v in epochs.items()]))
        write(N/'factor-states.json',sorted([(list(k),v) for k,v in actual.items()]))
        return a['pass_strict']
    def policy():
        p=read(N/'C00/unified_policy_receipt.json');o=read(N/'C00/observation_policy_receipt.json');q['policy']=p;q['observation_policy']=o
        ok=p['profile']==os.environ['UNIFIED_COMPAT_PROFILE'] and p['factor_delay_s']==.08 and o==dict(continuity_distance_m=2.,valid_status_and_covariance=False,strict_post_lock=False,transport='reliable_receipt',factor_label='GNSS_fixed',alignment='hold',precheck_fixes=3,init_max_dt_s=.02)
        if seq!='07_1128_outdoor_campus':
            ok=ok and prior.params(N)==prior.params(prior.OLD) and p==read(prior.OLD/'C00/unified_policy_receipt.json')
        return ok
    def count():
        s=read(N/'C00/adapter_summary.json');q['summary']=s
        return s['gnss_seen']==read(N/'expected_receipt_manifest.json')['gnss']['count']==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and s['gnss_queue_drop']==s['gnss_nonmonotonic']==s['strict_rejected']==0 and s['lio_submitted']>0 and s['gnss_submitted']>0
    def score():
        r=read(ROOT/'paired/candidate'/ds/'result.json');assert r['sequence']==seq and r['runtime_rate']==1 and not r['map_enabled']
        m=r['metrics_by_height']['48.22']['all'] if ds=='rtk-slam' else r['primary']
        q['accuracy']=m;q['historical_accuracy']=metrics(ds,seq,m);q['raw_continuity']=r['continuity'];return q['historical_accuracy']['passed']
    gate('runtime_before_and_after',lambda:all(runtime(p) for p in (ROOT/'candidate-build/runtime-binaries.json',ROOT/'runtime-after-replay/runtime-binaries.json',N/'runtime-binaries.json')))
    gate('immutable_sensor_payload',after_input);gate('native_and_callback_receipts',native_exec);gate('actual_strict_association',factor);gate('original_compatibility_profile',policy);gate('admission_accounted',count);gate('six_historical_metrics_and_exact_samples',score)
    if seq!='07_1128_outdoor_campus':
        try:q['prior_comparison'],c=prior.compare_traces(prior.OLD,N);checks.update(c)
        except Exception as e:checks['prior_trace_comparison']=False;q['errors']['prior_trace_comparison']=str(e)
    try:q['motion_compensated_continuity']={k:continuity(N/'C00/lio_local.tum',N/'C00'/f) for k,f in [('local','hf_local.tum'),('global','traj_online.txt')]}
    except Exception as e:checks['continuity_diagnostic_available']=False;q['errors']['continuity']=str(e)
    else:
        checks['continuity_diagnostic_available']=True
        t=q['motion_compensated_continuity']['global']['motion_compensated_step']['max_time_s']
        q['peak_recovery_context']=recovery_context(N/'C00',t)
    q['pass']=all(checks.values());write(ROOT/'p2e-report.json',q);print(json.dumps(q,indent=2));return 0 if q['pass'] else 2
def i2nav():
    seq=os.environ['SEQUENCE'];r=read(ROOT/'p2c2-report.json');p=ROOT/'i2nav-b2'
    q=dict(stage='P2-E-A-R1',dataset='i2nav-robot',sequence=seq,original_audit=r['checks'],strict_factors=r['association'],promotion=False,diagnostic_accuracy=r.get('diagnostic_accuracy'))
    q['historical_accuracy']=metrics('i2nav-robot',seq,r['paired_accuracy']) if 'paired_accuracy' in r else None
    q['runtime_identity']=all(runtime(x) for x in (ROOT/'candidate-build/runtime-binaries.json',ROOT/'candidate-after-replay/runtime-binaries.json',p/'runtime-binaries.json'))
    q['motion_compensated_continuity']=dict(global_=continuity(p/'lio_local.tum',p/'traj_online.txt'))
    if (p/'hf_local.tum').is_file():q['motion_compensated_continuity']['local']=continuity(p/'lio_local.tum',p/'hf_local.tum')
    q['canonical_cdr']=read(ROOT/'input-before.json')
    q['immutable_sensor_payload']=i2input.verify(Path.cwd(),seq,os.environ['CASE_ROUTE'],q['canonical_cdr'])
    q['pass']=r['pass'] and q['runtime_identity'] and q['historical_accuracy'] is not None and q['historical_accuracy']['passed'] and q['immutable_sensor_payload']
    write(ROOT/'p2e-report.json',q);print(json.dumps(q,indent=2));return 0 if q['pass'] else 2
def repeat(ds,seq):
    root=ROOT/'repeats';paths=[root/str(i) for i in range(1,4)]
    reports=[read(p/'p2e-report.json') for p in paths];q=dict(stage='P2-E-A-R1',dataset=ds,sequence=seq,repeats=3,reports_pass=all(r['pass'] for r in reports),comparisons=[],promotion=False)
    lim=prior.REQ['compatibility_limits']
    for a,b in ((0,1),(0,2),(1,2)):
        A,B=paths[a]/'native',paths[b]/'native'
        z,c=prior.compare_traces(A,B)
        q['comparisons'].append(dict(pair=[a+1,b+1],details=z,checks=c,pass_pair=all(c.values())))
    q['same_input']=all(read(p/'input-before.json')==read(paths[0]/'input-before.json') for p in paths)
    q['same_binary']=all(runtime(p/'native/runtime-binaries.json') for p in paths)
    q['pass']=q['reports_pass'] and q['same_input'] and q['same_binary'] and all(x['pass_pair'] for x in q['comparisons'])
    write(ROOT/'p2e-repeat.json',q);print(json.dumps(q,indent=2));return 0 if q['pass'] else 2
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='i2nav-input':write(ROOT/'input-before.json',i2input.before(Path.cwd(),os.environ['SEQUENCE'],os.environ['CASE_ROUTE']))
    elif mode=='input':input_admission(os.environ['DATASET'],os.environ['SEQUENCE'])
    elif mode=='native':sys.exit(native(os.environ['DATASET'],os.environ['SEQUENCE']))
    elif mode=='i2nav':sys.exit(i2nav())
    elif mode=='repeat':sys.exit(repeat(os.environ['DATASET'],os.environ['SEQUENCE']))
    else:raise ValueError(mode)

