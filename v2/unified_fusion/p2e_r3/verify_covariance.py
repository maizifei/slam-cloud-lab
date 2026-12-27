#!/usr/bin/env python3
"""Separate experiment integrity from historical symmetric accuracy parity."""
import csv, json, math, os, sys, itertools
from pathlib import Path
ROOT=Path('evidence')
def load(p):return json.loads(Path(p).read_text())
def write(p,d):Path(p).write_text(json.dumps(d,indent=2,allow_nan=False)+'\n')
def rows(p):
    with Path(p).open() as f:return list(csv.DictReader(f))
def sig(r,which):return tuple(r[which+'_'+k] for k in ('state','reason','accept'))
def near(a,b):return math.isclose(float(a),float(b),rel_tol=1e-9,abs_tol=1e-9)
def audit_run():
    import yaml
    n=ROOT/'native/C00';r=load(ROOT/'p2e-report.json');p=os.environ['P2E_COVARIANCE_POLICY']
    config=yaml.safe_load((n/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert config['gnss_covariance_policy']==p and config['factor_delay_s']==.08
    q=rows(n/'gnss_quality.csv');c=rows(n/'gnss_covariance_selection.csv');opt=rows(n/'optimized_state.csv')
    qmap={float(a['timestamp']):a for a in q if a['reason']!='lio_unavailable'}
    assert c and len(qmap)==len(c) and len(qmap)==len(set(float(a['timestamp']) for a in c))
    optkeys={(float(a['timestamp']),float(a['report_timestamp'])) for a in opt}
    alternatives=[];future_latest=0;rescued=0;used=0
    for a in c:
        t=float(a['timestamp']);process=float(a['process_t']);state=float(a['causal_state_t']);report=float(a['causal_report_t'])
        b=qmap[t];which='causal' if p=='causal_report_history' else 'legacy'
        assert a['policy']==p and process>=t
        assert sig(a,'actual')==sig(a,which)==(b['state'],b['reason'],b['accepted'])
        assert near(a[which+'_nis'],b['nis_proxy']) and a[which+'_used']==b['cov_valid']
        if state>=0:
            assert state<=report<=t and t-state<=2.000001 and (state,report) in optkeys
        else:assert report==-1. and a['causal_used']=='0'
        if a['causal_used']=='1':assert state>=0;used+=1
        if float(a['legacy_state_t'])>t:
            future_latest+=1
            if a['causal_used']=='1':rescued+=1
        if sig(a,'legacy')!=sig(a,'causal'):alternatives.append(a)
    structural={k:v for k,v in r['checks'].items() if k!='six_historical_metrics_and_exact_samples'}
    passed=all(structural.values()) and r['historical_accuracy']['exact_sample_count']
    result=dict(policy=p,integrity_pass=passed,structural=structural,legacy_historical_accuracy_pass=r['historical_accuracy']['passed'],metrics=r['historical_accuracy']['checks'],covariance_rows=len(c),causal_used=used,latest_future_count=future_latest,future_latest_replaced_by_causal=rescued,shadow_decision_differences=len(alternatives),shadow_alternatives=alternatives,peak=r['motion_compensated_continuity']['global']['motion_compensated_step'],promotion=False)
    write(ROOT/'p2e-covariance-run.json',result);print(json.dumps(result,indent=2))
    return 0 if passed else 2
def audit_repeat():
    policy=os.environ['P2E_COVARIANCE_POLICY'];paths=[ROOT/'repeats'/str(i) for i in (1,2,3)]
    q=[load(p/'p2e-covariance-run.json') for p in paths];old=load(ROOT/'p2e-repeat.json')
    assert all(a['policy']==policy for a in q)
    pairs=[]
    for (i,p),(j,r) in itertools.combinations(enumerate(paths,1),2):
        def gate(x):
            return {a['timestamp']:(a['state'],a['reason'],a['accepted']) for a in rows(x/'native/C00/gnss_quality.csv')}
        def hold(x):
            return {a['timestamp']:(a['hold'],a['force_keyframe_request']) for a in rows(x/'native/C00/hold_decisions.csv')}
        def cov(x):
            return {a['timestamp']:(a['causal_state_t'],a['causal_report_t'],a['causal_used']) for a in rows(x/'native/C00/gnss_covariance_selection.csv')}
        g,h=gate(p),gate(r);ga,ha=hold(p),hold(r);c,d=cov(p),cov(r)
        assert set(g)==set(h) and set(ga)==set(ha) and set(c)==set(d)
        delta=lambda a,b:[k for k in a if a[k]!=b[k]]
        md=[dict(metric=a['metric'],arm=a['arm'],delta=abs(a['value']-b['value']),tolerance=a['tolerance'],within=abs(a['value']-b['value'])<=a['tolerance']) for a,b in zip(q[i-1]['metrics'],q[j-1]['metrics']) if a['arm']=='hf']
        pairs.append(dict(pair=[i,j],gate_differences=delta(g,h),hold_differences=delta(ga,ha),causal_snapshot_selection_differences=len(delta(c,d)),hf_metric_spread=md,repeatability_pass=not delta(g,h) and not delta(ga,ha) and all(a['within'] for a in md)))
    structural=all(a['integrity_pass'] for a in q) and old['same_input'] and old['same_binary']
    stable=all(a['repeatability_pass'] for a in pairs) and all(all(a['checks'].values()) for a in old['comparisons'])
    result=dict(policy=policy,execution_integrity=structural,repeatability_pass=stable,original_regression_pass=old['pass'],runs=q,comparisons=pairs,scope='causal report trace experiment, no admission or default promotion',promotion=False)
    write(ROOT/'p2e-covariance-repeat.json',result);print(json.dumps(result,indent=2))
    # Legacy can reproduce the known intermittent condition; preserve it as control
    # evidence, not a false acceptance. Candidate must satisfy stricter state parity.
    return 0 if structural and (policy=='legacy_trace' or stable) else 2
def audit_cross():
    base=Path('cross')
    paths={a:base/('p2e-a-r3-campus07-'+a) for a in ('legacy_trace','causal_report_history')}
    r={k:load(p/'p2e-covariance-repeat.json') for k,p in paths.items()}
    assert all(r[k]['policy']==k for k in paths)
    control,causal=paths.values()
    same_input=load(control/'input-before.json')==load(causal/'input-before.json')
    same_binary=load(control/'candidate-build/runtime-binaries.json')==load(causal/'candidate-build/runtime-binaries.json')
    same_source=load(control/'candidate-build/source-receipt.json')==load(causal/'candidate-build/source-receipt.json')
    assert same_input and same_binary and same_source
    out=dict(stage='P2-E-A-R3',same_input_across_arms=same_input,same_binary_across_arms=same_binary,same_source_across_arms=same_source,
             arms={k:dict(execution_integrity=v['execution_integrity'],repeatability_pass=v['repeatability_pass'],historical_parity=v['original_regression_pass'],
             metrics=[a['metrics'] for a in v['runs']],peak=[a['peak'] for a in v['runs']],comparisons=v['comparisons']) for k,v in r.items()},promotion=False,admission=False)
    write(Path('p2e-covariance-cross.json'),out);print(json.dumps(out,indent=2))
    return 0 if all(v['execution_integrity'] for v in r.values()) and r['causal_report_history']['repeatability_pass'] else 2
if __name__=='__main__':sys.exit({'run':audit_run,'repeat':audit_repeat,'cross':audit_cross}[sys.argv[1]]())
