#!/usr/bin/env python3
"""All 17 cases from one immutable R4 runtime. No promotion."""
import json,sys
from pathlib import Path
from attest import files,sha,L
def read(p):return json.loads(Path(p).read_text())
def one(p,name):
    a=list(Path(p).rglob(name));assert len(a)==1,(str(p),name,len(a));return a[0]
def identity(p,kind):
    # Binary receipt lives in two folders in each artifact; don't depend on
    # actions/upload-artifact hierarchy flattening.
    parent=Path(p)
    for d in ('candidate-build','candidate-after-replay' if kind=='i2nav' else 'runtime-after-replay'):
        a=[x for x in parent.rglob('runtime-binaries.json') if x.parent.name==d]
        assert len(a)==1,(d,len(a))
        assert sha(a[0])==L['runtime']['files']['runtime-binaries.json'],('wrong binary receipt',d)
def directional(metrics):
    assert len(metrics)==6
    return all(abs(x['value']-x['baseline'])<=x['tolerance'] if x['arm']=='lio' else x['value']<=x['baseline']+x['tolerance'] for x in metrics)
def main():
    files('summary','r4-summary');old=read('r4-summary/p2e-b1-r4-summary.json')
    assert old['passed']==old['expected']==2
    rows=[]
    for c in old['cases']:
        r=c['report'];assert c['pass_case'] and r['pass'] and all(r['checks'].values())
        a=r['r3_report']['original_lifecycle_report']
        rows.append(dict(sequence=c['sequence'],dataset='i2nav-robot',pass_case=True,provenance='R4 same frozen runtime run 52219920829',historical_accuracy=a['historical_accuracy'],factor_counts=a['strict_factors']['counts'],future_lio_lifecycle=r['future_lio_lifecycle']))
    for seq in L['i2nav_prior']:
        p=Path('results')/('p2ec1-i2nav-'+seq);z=dict(sequence=seq,dataset='i2nav-robot',pass_case=False)
        try:
            identity(p,'i2nav');r=read(one(p,'p2e-b1-r4.json'));assert r['sequence']==seq
            a=r['r3_report']['original_lifecycle_report']
            z.update(pass_case=r['pass'] and all(r['checks'].values()),historical_accuracy=a['historical_accuracy'],factor_counts=a['strict_factors']['counts'],future_lio_lifecycle=r['future_lio_lifecycle'],metric_deltas_m=a['metric_deltas_m'])
        except Exception as e:z['error']=repr(e)
        rows.append(z)
    for seq in ('construction_seq1','construction_seq2','stadtgarten_seq1','stadtgarten_seq2','06_1128_outdoor_campus','01_0705_outdoor_open-sky','02_0702_outdoor_open-sky','03_1128_outdoor_campus'):
        ds='rtk-slam' if seq.startswith(('construction','stadtgarten')) else 'msn-de'
        p=Path('results')/('p2ec1-native-'+seq);z=dict(sequence=seq,dataset=ds,pass_case=False)
        try:
            identity(p,'native');r=read(one(p,'p2e-b1.json'));t=read(one(p,'p2e-covariance-run.json'))
            assert (r['sequence'],r['dataset'])==(seq,ds) and not list(p.rglob('future_lio_gate.csv'))
            z.update(pass_case=r['pass'] and t['integrity_pass'],historical_accuracy=r['historical_accuracy'],strict_factors=r.get('strict_factors'),continuity=r.get('motion_compensated_continuity'),covariance_trace_pass=t['integrity_pass'])
        except Exception as e:z['error']=repr(e)
        rows.append(z)
    p=Path('results/p2ec1-campus07');z=dict(sequence='07_1128_outdoor_campus',dataset='msn-de',pass_case=False)
    try:
        identity(p,'native');r=read(one(p,'p2e-covariance-repeat.json'));assert r['policy']=='causal_report_history'
        assert len(r['runs'])==3 and not list(p.rglob('future_lio_gate.csv'))
        z.update(pass_case=r['execution_integrity'] and r['repeatability_pass'] and all(directional(x['metrics']) for x in r['runs']),repeatability_pass=r['repeatability_pass'],historical_symmetric_parity=r['original_regression_pass'],historical_accuracy_runs=[x['metrics'] for x in r['runs']],covariance_trace_pass=all(x['integrity_pass'] for x in r['runs']))
    except Exception as e:z['error']=repr(e)
    rows.append(z)
    assert len(rows)==len({r['sequence'] for r in rows})==17
    passed=sum(bool(x['pass_case']) for x in rows)
    deferred=sum(x.get('future_lio_lifecycle',{}).get('enqueued',0) for x in rows if x['pass_case'])
    out=dict(stage='P2-E-C1',runtime_artifact=L['runtime']['artifact'],cases=rows,expected=17,passed=passed,same_runtime_coverage=passed==17,actual_future_lio_enqueued=deferred,actual_future_branch_exercised=deferred>0,full_17_case_admission=False,freeze_ready=False,promotion=False,notes='Even 17 same-runtime passes require explicit C2 review; deterministic forced future-epoch exercise is separately required if no real deferrals occurred.')
    Path('p2e-c1-summary.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print(json.dumps(out,indent=2));return 0 if passed==17 else 2
if __name__=='__main__':sys.exit(main())
