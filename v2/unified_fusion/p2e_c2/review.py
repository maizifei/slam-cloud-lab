#!/usr/bin/env python3
"""P2-E-C2: audit archived real replay evidence; never rerun or promote."""
import collections,csv,hashlib,importlib.util,json,math,os,sys,urllib.request
from pathlib import Path
H=Path(__file__).resolve().parent
U=H.parent
def read(p):return json.loads(Path(p).read_text())
def write(p,v):Path(p).write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
LOCK=read(H/'lock.json')
BASE=Path('inputs')
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def same(a,b):return a==b
def rows(p):
    with Path(p).open() as f:return list(csv.DictReader(f))
def loadmod(name,p):
    s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
FUTURE=loadmod('future',U/'p2e_b1_r4/audit.py')
LIFE=loadmod('lifecycle',U/'p2e_b1_r1/audit.py')
R4=read(U/'p2e_c1/lock.json')['runtime']
METRICS={'rmse_3d_m','rmse_horizontal_m','rmse_vertical_m'}
def tree(key):
    p=BASE/key; l=LOCK[key];a=[]
    for f in sorted((x for x in p.rglob('*') if x.is_file()),key=lambda x:x.relative_to(p).as_posix()):
        assert not f.is_symlink()
        a.append([f.relative_to(p).as_posix(),f.stat().st_size,sha(f)])
    h=hashlib.sha256(json.dumps(a,sort_keys=True,separators=(',',':')).encode()).hexdigest()
    assert (h,len(a),sum(x[1] for x in a))==(l['tree_sha256'],l['file_count'],l['uncompressed_bytes']),(key,h,len(a))
    return p
def keys(group):
    if group=='runtime':return ['runtime','c1','c1r1']
    return ['c1r1']+[k for k,v in LOCK.items() if v['group']==group]
def metadata(group):
    result={}
    for key in keys(group):
        l=LOCK[key]['artifact']
        url='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(l['id'])
        with urllib.request.urlopen(urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:a=json.load(r)
        got=dict(id=a['id'],name=a['name'],digest=a['digest'],size_in_bytes=a['size_in_bytes'],expired=a['expired'],run_id=a['workflow_run']['id'],head_sha=a['workflow_run']['head_sha'])
        assert got==l and not got['expired'],(key,got,l)
        result[key]=got
    write(group+'-metadata.json',result)
def runtime():
    p=tree('runtime');old=tree('c1');new=tree('c1r1')
    assert set(x.name for x in p.iterdir())==set(R4['files'])
    for k,h in R4['files'].items():assert sha(p/k)==h
    for line in (p/'SHA256SUMS').read_text().splitlines():
        h,f=line.split(maxsplit=1);assert sha(p/f.lstrip('*'))==h
    a=read(p/'runtime-binaries.json');b=read(p/'r2-runtime-binaries.json')
    assert a['linked_objects']==b['linked_objects'] and len(a['linked_objects'])==147
    assert a['executables']['super_lio_node']==b['executables']['super_lio_node'] and a['executables']['rtk_hf_estimator']!=b['executables']['rtk_hf_estimator']
    source=read(p/'source-receipt.json');parent=read(p/'r2-source-receipt.json')
    af,bf=source['source_files'],parent['source_files'];assert set(af)-set(bf)=={'src/future_lio_gate.h'} and not set(bf)-set(af)
    assert [k for k in bf if af[k]!=bf[k]]==['src/estimator.cpp']
    f=read(p/'future-source-receipt.json')
    assert f['reversible'] and f['before']==bf['src/estimator.cpp'] and f['after']==af['src/estimator.cpp'] and f['header_sha256']==af['src/future_lio_gate.h']
    x=read(old/'p2e-c1-summary.json');y=read(new/'p2e-c1-r1-summary.json')
    assert x['passed']==16 and y['passed']==17 and y['same_runtime_coverage'] and x['runtime_artifact']==y['runtime_artifact']==R4['artifact']
    assert y['prior_summary']==LOCK['c1']['artifact']
    assert y['prior_building02_failure']==next(r for r in x['cases'] if r['sequence']=='building02')
    assert [r for r in x['cases'] if r['sequence']!='building02']==[r for r in y['cases'] if r['sequence']!='building02']
    assert all(r['pass_case'] for r in y['cases']) and len({r['sequence'] for r in y['cases']})==17
    assert not y['promotion'] and not y['freeze_ready']
    write('runtime-review.json',dict(pass_review=True,runtime_artifact=R4['artifact'],runtime_members=len(R4['files']),linked_objects=len(a['linked_objects']),executables=a['executables'],source_receipt=source,source_delta={'modified':['src/estimator.cpp'],'added':['src/future_lio_gate.h']},unchanged_prior_cases=16,building02_replaced=True))
def identity(p,kind):
    for d in ('candidate-build','candidate-after-replay' if kind=='i2nav' else 'runtime-after-replay'):
        a=[x for x in p.rglob('runtime-binaries.json') if x.parent.name==d]
        assert len(a)==1,(str(p),d,len(a))
        assert sha(a[0])==R4['files']['runtime-binaries.json']
def metrics(a):
    assert len(a)==6 and {(m['arm'],m['metric']) for m in a}=={(arm,m) for arm in ('lio','hf') for m in METRICS}
    out=[]
    for m in a:
        v,b,t=(m[k] for k in ('value','baseline','tolerance'))
        assert all(math.isfinite(q) and q>=0 for q in (v,b,t))
        assert math.isclose(t,max(.01,.05*b),rel_tol=1e-12,abs_tol=1e-12)
        sym=abs(v-b)<=t;direction=sym if m['arm']=='lio' else v<=b+t
        assert m['pass_metric']==sym and direction
        out.append(dict(arm=m['arm'],metric=m['metric'],value=v,baseline=b,tolerance=t,symmetric=sym,directional=direction))
    return out
def rm(m,arm,metric):return next(x['value'] for x in m if (x['arm'],x['metric'])==(arm,metric))
def continuity(r):
    c=r['motion_compensated_continuity']
    for k in ('local','global'):
        s=c[k]['motion_compensated_step'];assert s['samples']>0 and all(math.isfinite(s[x]) and s[x]>=0 for x in ('max_m','p95_m','p99_m','rms_m'))
    return c
def causal(p,r,report):
    n=p/'native/C00';cfg=(n/'adapter_params.yaml').read_text()
    assert 'gnss_covariance_policy: causal_report_history' in cfg and 'factor_delay_s: 0.08' in cfg
    assert report['policy']=='causal_report_history' and report['integrity_pass']
    sig=lambda a,k:tuple(a[k+'_'+x] for x in ('state','reason','accept'))
    q=rows(n/'gnss_quality.csv');c=rows(n/'gnss_covariance_selection.csv');opt=rows(n/'optimized_state.csv')
    qmap={float(a['timestamp']):a for a in q if a['reason']!='lio_unavailable'}
    assert c and len(qmap)==len(c)==len({float(a['timestamp']) for a in c})
    optkeys={(float(a['timestamp']),float(a['report_timestamp'])) for a in opt}
    used=future=replaced=alternatives=0
    for a in c:
        t,proc,state,rt=(float(a[k]) for k in ('timestamp','process_t','causal_state_t','causal_report_t'))
        b=qmap[t];assert a['policy']=='causal_report_history' and proc>=t
        assert sig(a,'actual')==sig(a,'causal')==(b['state'],b['reason'],b['accepted'])
        assert math.isclose(float(a['causal_nis']),float(b['nis_proxy']),rel_tol=1e-9,abs_tol=1e-9) and a['causal_used']==b['cov_valid']
        if state>=0:assert state<=rt<=t and t-state<=2.000001 and (state,rt) in optkeys
        else:assert rt==-1 and a['causal_used']=='0'
        if a['causal_used']=='1':assert state>=0;used+=1
        if float(a['legacy_state_t'])>t:
            future+=1;replaced+=a['causal_used']=='1'
        alternatives+=sig(a,'legacy')!=sig(a,'causal')
    result=dict(covariance_rows=len(c),causal_used=used,latest_future_count=future,future_latest_replaced_by_causal=replaced,shadow_decision_differences=alternatives)
    assert all(report[k]==v for k,v in result.items())
    return result
def native_one(p,r,report):
    assert r['historical_accuracy']['exact_sample_count']
    assert all(v for k,v in r['checks'].items() if k!='six_historical_metrics_and_exact_samples')
    s=r['strict_factors']
    assert s['pass_strict'] and s['raw_buffer_state_multiset_equal'] and all(s[k]==0 for k in ('raw_buffer_missing','buffer_raw_missing','invalid_count'))
    assert s['raw_counts'] and all(s['buffer_counts'][k+':buffered']==v for k,v in s['raw_counts'].items())
    assert max(s['max_abs_s'].values())<=.025001
    assert r['policy']['factor_delay_s']==.08
    assert r['policy']['profile']==('native_10hz' if r['dataset']=='rtk-slam' else 'msn_1hz_legacy')
    assert not list(p.rglob('future_lio_gate.csv'))
    m=metrics(r['historical_accuracy']['checks']);assert m==metrics(report['metrics'])
    return dict(metrics=m,strict_factors=s,policy=r['policy'],covariance_policy='causal_report_history',covariance=causal(p,r,report),continuity=continuity(r),peak_recovery_context=r.get('peak_recovery_context',{}))
def native_case(p,c):
    identity(p,'native')
    seq=c['sequence']
    if seq=='07_1128_outdoor_campus':
        rep=read(p/'p2e-covariance-repeat.json');assert rep['execution_integrity'] and rep['repeatability_pass'] and not rep['original_regression_pass'] and rep['policy']=='causal_report_history'
        assert len(rep['runs'])==3 and len(rep['comparisons'])==3
        runs=[];gates=[];holds=[]
        for i in (1,2,3):
            q=p/'repeats'/str(i);r=read(q/'p2e-report.json');a=read(q/'p2e-covariance-run.json')
            assert (r['dataset'],r['sequence'])==(c['dataset'],seq) and a==rep['runs'][i-1]
            assert a['metrics']==c['historical_accuracy_runs'][i-1]
            runs.append(native_one(q,r,a))
            n=q/'native/C00'
            gates.append({x['timestamp']:(x['state'],x['reason'],x['accepted']) for x in rows(n/'gnss_quality.csv')})
            holds.append({x['timestamp']:(x['hold'],x['force_keyframe_request']) for x in rows(n/'hold_decisions.csv')})
        assert gates[0]==gates[1]==gates[2] and holds[0]==holds[1]==holds[2]
        assert all(x['repeatability_pass'] and not x['gate_differences'] and not x['hold_differences'] for x in rep['comparisons'])
        return dict(sequence=seq,dataset=c['dataset'],runs=runs,repeatability=rep['comparisons'])
    r=read(p/'p2e-b1.json');a=read(p/'p2e-covariance-run.json')
    assert (r['dataset'],r['sequence'])==(c['dataset'],seq) and r['pass'] and all(r['checks'].values())
    assert r['historical_accuracy']==c['historical_accuracy'] and r['strict_factors']==c['strict_factors']
    return dict(sequence=seq,dataset=c['dataset'],runs=[native_one(p,r,a)])
def i2nav_case(p,c):
    identity(p,'i2nav')
    seq=c['sequence'];e=p/'evidence';n=e/'i2nav-b2';r=read(e/'p2e-b1-r4.json');q=read(e/'p2e-b1.json')
    assert r['sequence']==seq and r['pass'] and all(r['checks'].values()) and q['sequence']==seq
    r3=r['r3_report'];a=r3['original_lifecycle_report'];assert r3['pass'] and a['pass'] and all(r3['checks'].values()) and all(a['checks'].values())
    assert len(r3['callback_receipts'])==4 and all(v['exact'] for v in r3['callback_receipts'].values())
    assert r3['startup_gate']['ready'] and r3['startup_gate']['pre_resume_trace_empty']
    assert a['historical_accuracy']==c['historical_accuracy'] and a['strict_factors']['counts']==c['factor_counts']
    assert a['historical_accuracy']['exact_sample_count'] and q['runtime_identity'] and q['immutable_sensor_payload'] and q['startup_pass'] and q['legacy_zero_delay_preserved']
    assert q['covariance_policy']=='legacy_latest'
    s=a['strict_factors'];assert s['association_pass'] and s['raw_actual_epoch_multiset_equal'] and s['accepted_actual_state_multiset_equal']
    assert all(s[k]==0 for k in ('raw_rejected_or_outside','buffer_rejected_or_outside','missing_raw_epochs','missing_buffer_epochs'))
    assert s['max_abs_buffered_dt_s']<=.025001
    summary=read(n/'adapter_summary.json')
    raw_lio=collections.Counter();raw_oem=[]
    for line in (n/'hf.log').open(errors='replace'):
        if line.startswith('HF_E2BR_ASSOC,LioAbsolute,'):
            z=line.strip().split(',');assert len(z)==7
            if z[-1]=='1':raw_lio[float(z[2])]+=1
        if 'HF_E2BR_ASSOC,OEM7_position,' in line:raw_oem.append(float(line.split('HF_E2BR_ASSOC,OEM7_position,',1)[1].split(',')[0]))
    assert sum(raw_lio.values())==summary['lio_submitted'] and all(v==1 for v in raw_lio.values())
    f=FUTURE.close(rows(n/'future_lio_gate.csv'),raw_lio)
    assert f==r['future_lio_lifecycle']==c['future_lio_lifecycle']
    received={int(x)/1e9 for x in (n/'gnss_received_ns.txt').read_text().splitlines()}
    life=[dict(event=x['event'],**{k:float(x[k]) for k in ('epoch','oldest','lo','hi')}) for x in rows(n/'gnss_admission_lifecycle.csv')]
    assert all(math.isfinite(x[k]) for x in life for k in ('epoch','oldest','lo','hi'))
    first=float((n/'hf_local.tum').read_text().splitlines()[0].split()[0])
    l=LIFE.check_trace(life,summary,first,received,{'prehistory_count':int(seq=='building01'),'prehistory_epoch':1745722633.0})
    matched=set(l.pop('matched_epochs'));assert l==a['lifecycle']
    assert len(raw_oem)==len(set(raw_oem))==summary['gnss_submitted'] and set(raw_oem)<=matched
    p2=read(e/'p2c2-report.json')
    bad=[k for k,v in p2['checks'].items() if not v]
    assert bad==(['no_lio_submission_loss_and_admission_accounted'] if seq=='building01' else [])
    assert p2['policy']['profile']=='i2nav_1hz_legacy' and p2['policy']['factor_delay_s']==0
    m=metrics(a['historical_accuracy']['checks'])
    return dict(sequence=seq,dataset=c['dataset'],runs=[dict(metrics=m,strict_factors=s,policy=p2['policy'],covariance_policy='legacy_latest',continuity=continuity(q),future_lio=f,gnss_lifecycle=l,original_failed_checks=bad)])
def group(kind):
    p=tree('c1r1');s=read(p/'p2e-c1-r1-summary.json');assert s['passed']==s['expected']==17
    expected={r['sequence']:r for r in s['cases']};out=[]
    for k in keys(kind)[1:]:
        c=expected[k];assert c['pass_case'];p=tree(k)
        r=i2nav_case(p,c) if kind=='i2nav' else native_case(p,c)
        r['artifact']=LOCK[k]['artifact'];out.append(r);print('PASS',kind,k,flush=True)
    assert len(out)==(8 if kind=='i2nav' else 9)
    write(kind+'-review.json',dict(pass_review=True,cases=out))
def aggregate():
    r=read('reviews/runtime/runtime-review.json')
    a=read('reviews/native/native-review.json');b=read('reviews/i2nav/i2nav-review.json')
    assert all(x['pass_review'] for x in (r,a,b))
    cases=a['cases']+b['cases'];assert len(cases)==len({c['sequence'] for c in cases})==17
    count=collections.Counter(c['dataset'] for c in cases);assert dict(count)=={'rtk-slam':4,'msn-de':5,'i2nav-robot':8}
    unique=[m for c in cases for m in c['runs'][0]['metrics']];allm=[m for c in cases for run in c['runs'] for m in run['metrics']]
    assert len(unique)==102 and len(allm)==114 and all(m['directional'] for m in allm)
    failures=[(c['sequence'],i+1,m['arm'],m['metric']) for c in cases for i,run in enumerate(c['runs']) for m in run['metrics'] if not m['symmetric']]
    assert failures==[('07_1128_outdoor_campus',i,'hf',m) for i in (1,2,3) for m in ('rmse_3d_m','rmse_horizontal_m')]
    future=sum(run.get('future_lio',{}).get('enqueued',0) for c in cases for run in c['runs']);assert future==4
    data=[]
    for c in cases:
        run=c['runs'][0];m=run['metrics']
        data.append(dict(dataset=c['dataset'],sequence=c['sequence'],profile=run['policy']['profile'],covariance=run['covariance_policy'],lio_3d_m=rm(m,'lio','rmse_3d_m'),hf_3d_m=rm(m,'hf','rmse_3d_m'),global_peak_m=max(x['continuity']['global']['motion_compensated_step']['max_m'] for x in c['runs']),local_peak_m=max(x['continuity']['local']['motion_compensated_step']['max_m'] for x in c['runs'])))
    assert all(x['hf_3d_m']<x['lio_3d_m'] for x in data)
    out=dict(stage='P2-E-C2',same_runtime_regression_review=True,full_17_case_historical_regression_admission=True,development_freeze_recommended=True,production_admission=False,promotion=False,expected=17,passed=17,replay_invocations=19,directional_unique=102,symmetric_unique=sum(m['symmetric'] for m in unique),directional_invocations=114,symmetric_invocations=sum(m['symmetric'] for m in allm),symmetric_exceptions=failures,actual_future_enqueued_and_released=future,runtime=r,per_case=data,risks=['i2Nav legacy_latest zero-delay policy remains explicitly qualified only on eight original cases; causal i2Nav requires separate A/B','Native causal covariance selections vary between repeats; not bitwise determinism','Motion-compensated peaks are diagnostic; no product continuity threshold/admission','RTK historical physical DB3/CDR identity not proven despite same-run payload gates','FPV2/Mag4D older diagnostic profiles not R4-qualified; reference/calibration unresolved as documented','Prior-map optional source and world-frame arbitration not included in P2-E; Map-1 requires map-disabled equivalence'])
    write('p2e-c2-review.json',out);print(json.dumps(out,indent=2))
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='metadata':metadata(sys.argv[2])
    elif mode=='runtime':runtime()
    elif mode in ('native','i2nav'):group(mode)
    elif mode=='aggregate':aggregate()
    else:raise ValueError(mode)
