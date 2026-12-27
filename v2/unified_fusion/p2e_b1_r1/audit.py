#!/usr/bin/env python3
"""Explicit per-epoch closure. Retain original gate result; never allow post-start losses."""
import collections,csv,json,math,os,sys
from pathlib import Path
H=Path(__file__).resolve().parent
def read(p):return json.loads(Path(p).read_text())
def write(p,q):Path(p).write_text(json.dumps(q,indent=2,allow_nan=False)+'\n')
def check_trace(rows,s,first_local,received,expected):
    by=collections.defaultdict(list)
    first=[r for r in rows if r['event']=='first_history']
    assert len(first)==1
    t0=first[0]['epoch'];assert abs(first_local-t0)<=1e-6
    assert first[0]['oldest']==first[0]['lo']==first[0]['hi']==t0
    admitted=[]; matched=[]; excluded=[]
    for r in rows:
        event,t=r['event'],r['epoch']
        assert event in ('first_history','admitted','matched','no_bracket','bracket_gap')
        if event=='first_history':continue
        by[t].append(r)
        if event=='admitted':admitted.append(t)
        elif event=='matched':
            assert r['lo']<=t<=r['hi'] and r['hi']>r['lo']
            assert t-r['lo']<=.035000001 and r['hi']-t<=.035000001
            matched.append(t)
        else:
            # Only a witnessed epoch strictly before the FIRST graph state may be excluded.
            assert event=='no_bracket' and t<t0 and r['oldest']==t0 and r['lo']==-1 and r['hi']==t0,('unexpected unsupported epoch',r,t0)
            excluded.append(t)
    assert admitted==sorted(set(admitted)) and matched==sorted(set(matched))
    assert all(t in received for t in admitted)
    assert len(by)==len(admitted)
    assert all(len(v)==2 and v[0]['event']=='admitted' and v[1]['event'] in ('matched','no_bracket') for v in by.values())
    assert len(admitted)==s['gnss_admitted'] and len(matched)==s['gnss_matched']
    assert len(admitted)==len(matched)+len(excluded)
    assert s['gnss_seen']==len(received)==sum(s[k] for k in ('gnss_rejected','gnss_waiting','gnss_admitted','gnss_nonmonotonic'))
    assert all(s[k]==0 for k in ('gnss_queue_drop','gnss_pending_at_shutdown','lio_pending_at_shutdown','gnss_nonmonotonic','strict_rejected'))
    assert len(excluded)==expected['prehistory_count']
    if excluded:assert excluded==[admitted[0]]==[expected['prehistory_epoch']]
    return dict(first_state_t=t0,admitted=len(admitted),matched=len(matched),prehistory_epochs=excluded,matched_epochs=matched,closed=True)
def main():
    e=Path('evidence');p=e/'i2nav-b2';seq=os.environ['SEQUENCE']
    lock=read(H/'prior-lock.json')['cases'][seq];r=read(e/'p2c2-report.json');q=read(e/'p2e-b1.json')
    out=dict(stage='P2-E-B1-R1',sequence=seq,promotion=False,full_17_case_admission=False,checks={},errors={})
    def gate(k,fn):
        try:out['checks'][k]=bool(fn())
        except Exception as exc:out['checks'][k]=False;out['errors'][k]=f'{type(exc).__name__}: {exc}'
    s=read(p/'adapter_summary.json')
    def lifecycle():
        with (p/'gnss_admission_lifecycle.csv').open() as f:
            rows=[dict(event=x['event'],**{k:float(x[k]) for k in ('epoch','oldest','lo','hi')}) for x in csv.DictReader(f)]
        assert all(math.isfinite(x[k]) for x in rows for k in ('epoch','oldest','lo','hi'))
        received={int(x)/1e9 for x in (p/'gnss_received_ns.txt').read_text().splitlines()}
        t=float((p/'hf_local.tum').read_text().splitlines()[0].split()[0])
        l=check_trace(rows,s,t,received,lock);matched=set(l.pop('matched_epochs'))
        raw=[]
        for line in (p/'hf.log').open(errors='replace'):
            if 'HF_E2BR_ASSOC,OEM7_position,' in line:
                raw.append(float(line.split('HF_E2BR_ASSOC,OEM7_position,',1)[1].split(',')[0]))
        assert len(raw)==len(set(raw))==s['gnss_submitted'] and set(raw)<=matched
        out['lifecycle']=l
        return True
    def original():
        # Do not edit original report: the sole allowed false is the old equality predicate,
        # and only when the independently witnessed startup exclusion closes every admitted epoch.
        fail=[k for k,v in r['checks'].items() if not v]
        out['original_failed_checks']=fail
        if not lock['prehistory_count']:assert not fail
        else:assert fail==['no_lio_submission_loss_and_admission_accounted']
        return all(q[k] for k in ('runtime_identity','immutable_sensor_payload','startup_pass','legacy_zero_delay_preserved')) and r['association']['association_pass']
    def sentinel():
        old=lock['summary']
        # No change in data route/transport or effective factor count compared with actual B1.
        assert all(s[k]==old[k] for k in ('lio_received','lio_submitted','gnss_seen','gnss_rejected','gnss_waiting','gnss_admitted','gnss_matched','gnss_submitted'))
        assert r['association']['counts']==lock['factor_counts']
        a=q['historical_accuracy'];assert a['exact_sample_count'] and a['lio_symmetric_pass'] and a['hf_non_regression_pass']
        deltas={x['arm']+'/'+x['metric']:x['value']-lock['metrics'][x['arm']+'/'+x['metric']] for x in a['checks']}
        assert len(deltas)==6 and all(abs(v)<=.01 for v in deltas.values()),deltas
        out['metric_deltas_m']=deltas;out['historical_accuracy']=a;out['strict_factors']=r['association'];return True
    gate('original_gates_except_explicit_prehistory',original)
    gate('all_admitted_epochs_terminal_and_factors_matched',lifecycle)
    gate('same_b1_factor_counts_and_within_1cm_sentinel',sentinel)
    out['pass']=all(out['checks'].values());write(e/'p2e-b1-r1.json',out);print(json.dumps(out,indent=2));return 0 if out['pass'] else 2
if __name__=='__main__':sys.exit(main())
