#!/usr/bin/env python3
"""B2-R1 candidate and sentinel proof; never relax B2 structural gates."""
import importlib.util,json,math,sys,os
from pathlib import Path
H=Path(__file__).resolve().parent
spec=importlib.util.spec_from_file_location('p2e_b_base',H.parent/'p2e_b/audit.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
read,write=base.read,base.write
PARENT=base.C['runtime_binaries']
SEQS=('01_0705_outdoor_open-sky','03_1128_outdoor_campus')
def delta(p):
    v=read(p)
    assert v.keys()==PARENT.keys() and v['executables']==PARENT['executables'],'executable changed'
    a,b=PARENT['linked_objects'],v['linked_objects']
    assert a.keys()==b.keys() and len(a)==147
    changed=[k for k in a if a[k]!=b[k]]
    assert changed==['liblio.so'],changed
    assert a['liblio.so']['path']==b['liblio.so']['path']
    return v
def native():
    # The parent archive lock remains intact; only the one permitted linked library
    # differs in this diagnostic runtime. Use the exact built receipt in all B2 gates.
    r=Path('evidence/candidate-build/runtime-binaries.json')
    v=delta(r);base.C['runtime_binaries']=v
    return base.native(os.environ['SEQUENCE'])
def summary():
    old=read(H/'b2-results-lock.json');r=[]
    for seq in SEQS:
        p=Path('results')/('p2e-b2-r1-native-'+seq)
        q=p/'p2e-b1.json';c=p/'p2e-covariance-run.json'
        if not q.is_file() or not c.is_file():
            r.append(dict(sequence=seq,status='blocked_or_missing',pass_case=False));continue
        a,b=read(q),read(c);assert a['sequence']==seq
        rt=delta(p/'candidate-build/runtime-binaries.json')
        assert rt==delta(p/'runtime-after-replay/runtime-binaries.json')==delta(p/'native/runtime-binaries.json')
        checks=dict(structure_and_historical_non_regression=a['pass'],covariance_trace=b['integrity_pass'],runtime_delta_only_liblio=True)
        detail={}
        if seq==SEQS[0]:
            ref=old['open_sky_01']
            orig={(x['arm'],x['metric']):x for x in ref['historical_accuracy']['checks']}
            now={(x['arm'],x['metric']):x for x in a['historical_accuracy']['checks']}
            assert orig.keys()==now.keys()
            # Tight absolute sentinel guard against the actual passing B2 run, in
            # addition to unchanged historical B2 thresholds; no exact float equality asserted.
            detail['b2_metric_deltas_m']={k[0]+'/'+k[1]:now[k]['value']-orig[k]['value'] for k in orig}
            checks['actual_b2_sentinel_within_1cm']=all(abs(x)<=.01 for x in detail['b2_metric_deltas_m'].values())
            checks['exact_b2_factor_counts']=a['strict_factors']['raw_counts']==ref['strict_factors']['raw_counts']
            checks['same_historical_input']=read(p/'p2e-b1-input.json')['canonical_cdr']==ref['canonical_cdr']
        r.append(dict(sequence=seq,status='scored',checks=checks,details=detail,pass_case=all(checks.values()),historical_accuracy=a['historical_accuracy'],strict_factors=a['strict_factors'],covariance={k:b[k] for k in ('covariance_rows','causal_used','latest_future_count','future_latest_replaced_by_causal','shadow_decision_differences','peak')}))
    out=dict(stage='P2-E-B2-R1',cases=r,passed=sum(x['pass_case'] for x in r),expected=len(SEQS),promotion=False,full_17_case_admission=False)
    write('p2e-b2-r1-summary.json',out);print(json.dumps(out,indent=2))
    return 0 if all(x['pass_case'] for x in r) else 2
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='runtime':
        delta(sys.argv[2]);print('Only liblio.so differs from frozen R3 parent: PASS')
    elif mode=='native':sys.exit(native())
    elif mode=='summary':sys.exit(summary())
    else:raise ValueError(mode)
