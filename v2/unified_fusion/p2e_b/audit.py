#!/usr/bin/env python3
"""E-B1: independent archive/input/transport checks, symmetric parity and directional non-regression.
A passed score is not an admission or production promotion."""
import json,math,os,sys
from pathlib import Path
H=Path(__file__).resolve().parent
E=Path('evidence')
N=E/'native'
def read(p):return json.loads(Path(p).read_text())
def write(p,q):Path(p).write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
C=read(H/'candidate-lock.json')
L=read(H/'native-lock.json')
I=read(H/'i2nav-cases.json')['cases']
R=read(H/'i2nav-routes.json')
REG=read(H.parent/'p2e/regression-lock.json')
def case(seq):return next(x for x in REG['cases'] if x['sequence']==seq)
def preflight(seq,i2=False):
    sys.path.insert(0,str(H.parent/'p2e'));import preflight as p
    a=case(seq)
    hist=p.artifact(dict(artifact_id=a['artifact_id'],name=a['artifact_name'],run_id=a['run_id'],digest=a['artifact_sha256'],head_sha=a['head_sha']))
    runtime=p.artifact(C['runtime'])
    if i2:
        assert R[seq]['route']==os.environ['CASE_ROUTE'] and os.environ['REFERENCE_KEY']==R[seq].get('reference_key',seq)
        r=R[seq]
        if r['route']=='c3':
            assert int(os.environ['CONVERSION_RUN'])==r['run_id'] and os.environ['CONVERSION_NAME']==r['name']
            qualification=p.artifact(r)
            c=read(H.parents[1]/'benchmark_pair/c3/i2nav-conversion-lock.json')['cases'][seq]
            assert c['artifact_id']==r['artifact_id'] and c.get('run_id',r['run_id'])==r['run_id']
        else:qualification=p.artifact(dict(artifact_id=r['historical_conversion_artifact'],run_id=r['historical_conversion_run']))
        if seq not in ('building00','street02','parking00'):
            baseline=p.artifact(dict(artifact_id=I[seq]['historical_artifact_id'],digest='sha256:'+I[seq]['historical_artifact_sha256']))
        else:baseline=None # earlier P2-C2 locked, verified receipt
    else:
        baseline=p.artifact(L[seq]['archive'])
        if a['dataset']=='rtk-slam':qualification=p.artifact(p.read(p.HERE/'rtk-qualification-lock.json')[seq])
        elif seq.startswith('03_'):qualification=p.read(p.V2/'benchmark_pair/c3/msn-campus03-lock.json')
        else:qualification=p.read(p.V2/'benchmark_pair/c3/msn-source-lock.json')['cases'][seq]
    write(E/'p2e-b1-preflight.json',dict(sequence=seq,runtime=runtime,historical_paired=hist,historical_compact=baseline,qualification=qualification,promotion=False))
def rt(path):return read(path)==C['runtime_binaries']
def helpers():
    sys.path.insert(0,str(H.parent/'p2e'));import audit as old
    return old
def input_check(seq):
    old=helpers();m=read(N/'input-manifest.json');l=L[seq];v=Path('runner-input')
    assert m['sequence']==seq and m['dataset']==case(seq)['dataset']
    assert m['topic_inventory']==l['topic_inventory']
    assert read(N/'expected_receipt_manifest.json')==l['header_receipts'],'historical header tape mismatch'
    assert set(m['files'])==set(l['files'])
    assert all(m['files'][k]==l['files'][k] for k in m['files'] if not k.endswith('.db3'))
    assert old.after_input()
    cache=read(N/'cache-receipt.json');assert cache['verified_payload'] and cache['reference_excluded']
    db=next(k for k in m['files'] if k.endswith('.db3'))
    dbmatch=m['files'][db]==l['files'][db]
    if m['dataset']=='msn-de':
        assert dbmatch,'exact MSN DB required'
        if seq.startswith('03_'):q=read(H.parents[1]/'benchmark_pair/c3/msn-campus03-lock.json')
        else:q=read(H.parents[1]/'benchmark_pair/c3/msn-source-lock.json')['cases'][seq]
        assert m['files'][db]==q['db_sha256'] and m['files']['sensors/metadata.yaml']==q['metadata_sha256']
        assert {t[0]:t[2] for t in q['topics']}=={k:v['count'] for k,v in m['topic_inventory'].items()}
    else:
        p=read('qualified/source-lock.json');q=read('qualified/qualification.json');b=Path('runner-store')/m['contract_key']
        assert p['sequence']==seq and q['sequence']==seq and q['conversion_pass']
        s=read(N/'data-evidence/source-receipt.json')
        assert s['raw_sha256']==p['source_sha256'] and s['raw_bytes']==p['source_bytes']
        assert old.sha(b/'reference/control_points.csv')==p['reference_sha256'] and old.sha(b/'reference/rtk_quality_sidecar.txt')==p['sidecar_sha256']
        assert m['files']['sensors/metadata.yaml']==q['metadata_sha256']
    receipt=old.fingerprint();write(E/'input-before.json',receipt)
    write(E/'p2e-b1-input.json',dict(sequence=seq,physical_db_equal_to_historical=dbmatch,historical_header_receipt_exact=True,metadata_calibration_exact=True,cross_run_payload_equivalence_proven=dbmatch,canonical_cdr=receipt,promotion=False))
def metrics(seq,m):
    rows=[]
    b=case(seq)
    for label,v in b['metrics'].items():
        a,k=label.split('_',1);val=m[a][k]
        assert math.isfinite(val) and val>=0
        rows.append(dict(arm=a,metric=k,value=val,baseline=v['baseline'],tolerance=v['tolerance'],pass_metric=abs(val-v['baseline'])<=v['tolerance'],non_regression=val<=v['baseline']+v['tolerance'],delta=val-v['baseline']))
    count=all(m[a]['n']==b['counts'][a][1] for a in ('lio','hf'))
    return dict(checks=rows,exact_sample_count=count,passed=count and all(x['pass_metric'] for x in rows),lio_symmetric_pass=count and all(x['pass_metric'] for x in rows if x['arm']=='lio'),hf_non_regression_pass=count and all(x['non_regression'] for x in rows if x['arm']=='hf'),fusion_beats_lio={k:m['hf'][k]<m['lio'][k] for k in ('rmse_3d_m','rmse_horizontal_m','rmse_vertical_m')})
def near(a,b):
    if isinstance(a,dict):return isinstance(b,dict) and a.keys()==b.keys() and all(near(v,b[k]) for k,v in a.items())
    if isinstance(a,list):return isinstance(b,list) and len(a)==len(b) and all(near(x,y) for x,y in zip(a,b))
    if isinstance(a,float) and isinstance(b,(float,int)):return math.isclose(a,b,rel_tol=1e-12,abs_tol=1e-12)
    return a==b
def native(seq):
    old=helpers();prior=old.prior;ds=case(seq)['dataset'];h=L[seq]
    q=dict(stage='P2-E-'+os.getenv('P2E_BATCH','B1'),dataset=ds,sequence=seq,checks={},errors={},promotion=False,covariance_policy='causal_report_history')
    checks=q['checks']
    def gate(k,fn):
        try:checks[k]=bool(fn())
        except Exception as e:checks[k]=False;q['errors'][k]=f'{type(e).__name__}: {e}'
    def receipt():
        r=read(N/'execution-receipt.json');a=read(N/'association_audit.json');d=read(N/'sensor_delivery_audit.json')
        q['association']=a
        return (r['dataset'],r['sequence'])==(ds,seq) and all(r[k] for k in ('replay_pass','evaluation_pass','exact_callbacks','association_pass','heading_locked')) and all(v['pass_exact'] for v in d['variants']['C00'].values()) and a['state_every_n']==4 and a['delay_s']==.08 and not a['rejected'] and not a['buffered_outside_25ms']
    def factors():
        a,epochs,actual=prior.factors(N);q['strict_factors']=a
        return a['pass_strict']
    def policy():
        p=prior.params(N);a=p['adapter']
        assert a.pop('gnss_covariance_policy')=='causal_report_history'
        assert a.pop('gnss_gate_profile')==os.environ['UNIFIED_COMPAT_PROFILE']
        rate=10 if ds=='rtk-slam' else 1
        assert a.pop('gnss_rate_hz')==rate
        baseline_params=h['params'];assert baseline_params['adapter'].pop('gnss_rate_hz',rate)==rate
        q['policy']=read(N/'C00/unified_policy_receipt.json')
        q['observation_policy']=read(N/'C00/observation_policy_receipt.json')
        return near(p,baseline_params) and q['policy']['profile']==os.environ['UNIFIED_COMPAT_PROFILE'] and q['policy']['factor_delay_s']==.08 and q['observation_policy']==dict(continuity_distance_m=2.,valid_status_and_covariance=False,strict_post_lock=False,transport='reliable_receipt',factor_label='GNSS_fixed',alignment='hold',precheck_fixes=3,init_max_dt_s=.02) and all(old.sha(N/f)==d for f,d in h['config_hashes'].items())
    def count():
        s=read(N/'C00/adapter_summary.json');q['summary']=s
        return s['gnss_seen']==h['header_receipts']['gnss']['count']==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic')) and s['gnss_queue_drop']==s['gnss_nonmonotonic']==s['strict_rejected']==0 and s['lio_submitted']>0 and s['gnss_submitted']>0
    def score():
        r=read(E/'paired/candidate'/ds/'result.json');assert r['sequence']==seq and r['runtime_rate']==1 and not r['map_enabled']
        m=r['metrics_by_height']['48.22']['all'] if ds=='rtk-slam' else r['primary']
        q['accuracy']=m;q['historical_accuracy']=metrics(seq,m);q['raw_continuity']=r['continuity']
        return q['historical_accuracy']['passed']
    def cont():
        q['motion_compensated_continuity']={k:old.continuity(N/'C00/lio_local.tum',N/'C00'/f) for k,f in [('local','hf_local.tum'),('global','traj_online.txt')]}
        t=q['motion_compensated_continuity']['global']['motion_compensated_step']['max_time_s'];q['peak_recovery_context']=old.recovery_context(N/'C00',t)
        return True
    gate('runtime_before_and_after',lambda:all(rt(p) for p in (E/'candidate-build/runtime-binaries.json',E/'runtime-after-replay/runtime-binaries.json',N/'runtime-binaries.json')))
    gate('immutable_sensor_payload',lambda:old.after_input() and read(E/'p2e-b1-input.json')['historical_header_receipt_exact'])
    gate('native_and_callback_receipts',receipt);gate('actual_strict_association',factors);gate('original_compatibility_profile',policy);gate('admission_accounted',count);gate('six_historical_metrics_and_exact_samples',score);gate('continuity_diagnostic_available',cont)
    q['structural_pass']=all(v for k,v in checks.items() if k!='six_historical_metrics_and_exact_samples')
    q['pass']=q['structural_pass'] and q.get('historical_accuracy',{}).get('lio_symmetric_pass',False) and q.get('historical_accuracy',{}).get('hf_non_regression_pass',False)
    # R3 covariance verifier consumes this shape. Its independent trace gate runs next.
    write(E/'p2e-report.json',q);write(E/'p2e-b1.json',q);print(json.dumps(q,indent=2));return 0 if q['pass'] else 2
def i2nav(seq):
    old=helpers();r=read(E/'p2c2-report.json');p=E/'i2nav-b2'
    q=dict(stage='P2-E-B1',dataset='i2nav-robot',sequence=seq,covariance_policy='legacy_latest',original_audit=r['checks'],strict_factors=r['association'],promotion=False)
    q['historical_accuracy']=metrics(seq,r['paired_accuracy']) if 'paired_accuracy' in r else None
    q['runtime_identity']=all(rt(x) for x in (E/'candidate-build/runtime-binaries.json',E/'candidate-after-replay/runtime-binaries.json',p/'runtime-binaries.json'))
    q['canonical_cdr']=read(E/'input-before.json')
    q['immutable_sensor_payload']=old.i2input.verify(Path.cwd(),seq,os.environ['CASE_ROUTE'],q['canonical_cdr'])
    q['startup_pass']=(E/'p2e-startup.json').is_file() and read(E/'p2e-startup.json')['pass_startup']
    import yaml
    params=yaml.safe_load((p/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
    q['legacy_zero_delay_preserved']='gnss_covariance_policy' not in params and r['policy']['factor_delay_s']==0. and r['policy']['profile']=='i2nav_1hz_legacy' and not (p/'gnss_covariance_selection.csv').exists()
    q['motion_compensated_continuity']={'global':old.continuity(p/'lio_local.tum',p/'traj_online.txt')}
    if (p/'hf_local.tum').is_file():q['motion_compensated_continuity']['local']=old.continuity(p/'lio_local.tum',p/'hf_local.tum')
    q['structural_pass']=all(v for k,v in r['checks'].items() if k!='historical_rmse') and all(q[k] for k in ('runtime_identity','immutable_sensor_payload','startup_pass','legacy_zero_delay_preserved'))
    a=q['historical_accuracy'] or {};q['pass']=q['structural_pass'] and a.get('lio_symmetric_pass',False) and a.get('hf_non_regression_pass',False)
    write(E/'p2e-b1.json',q);print(json.dumps(q,indent=2));return 0 if q['pass'] else 2
def summary(batch='B1'):
    rows=[]
    b2={'01_0705_outdoor_open-sky','02_0702_outdoor_open-sky','03_1128_outdoor_campus'}
    seqs=sorted(b2) if batch=='B2' else [x for x in L if x not in b2]+list(R)
    for seq in seqs:
        ds=case(seq)['dataset'];kind='i2nav' if ds=='i2nav-robot' else 'native';p=Path('results')/f'p2e-{batch.lower()}-{kind}-{seq}'
        files=list(p.rglob('p2e-b1.json'))
        if len(files)!=1:rows.append(dict(sequence=seq,dataset=ds,status='missing_or_blocked_before_score',pass_case=False));continue
        q=read(files[0]);assert (q['sequence'],q['dataset'])==(seq,ds)
        if kind=='native':
            trace=list(p.rglob('p2e-covariance-run.json'));trace_pass=len(trace)==1 and read(trace[0])['integrity_pass']
        else:trace_pass=None
        rows.append(dict(sequence=seq,dataset=ds,status='scored',pass_case=q['pass'] and trace_pass is not False,covariance_trace_pass=trace_pass,structural_pass=q['structural_pass'],historical_accuracy=q.get('historical_accuracy'),policy=q.get('covariance_policy'),continuity=q.get('motion_compensated_continuity')))
    deferred=sorted(b2) if batch=='B1' else []
    q=dict(stage='P2-E-'+batch,cases=rows,expected=len(rows),scored=sum(x['status']=='scored' for x in rows),passed=sum(x['pass_case'] for x in rows),deferred=deferred,campus07_prior_r3r1=True,full_17_case_admission=False,promotion=False)
    write('p2e-'+batch.lower()+'-summary.json',q);print(json.dumps(q,indent=2));return 0 if all(x['pass_case'] for x in rows) else 2
if __name__=='__main__':
    mode=sys.argv[1];seq=os.getenv('SEQUENCE')
    if mode=='preflight':preflight(seq)
    elif mode=='preflight-i2nav':preflight(seq,True)
    elif mode=='runtime':assert rt(sys.argv[2])
    elif mode=='input':input_check(seq)
    elif mode=='native':sys.exit(native(seq))
    elif mode=='i2nav':sys.exit(i2nav(seq))
    elif mode=='summary':sys.exit(summary())
    elif mode=='summary-b2':sys.exit(summary('B2'))
    else:raise ValueError(mode)
