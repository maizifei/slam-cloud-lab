#!/usr/bin/env python3
"""Generalize R1 per-epoch audit to the six B1-passed sequences, without lowering gates."""
import collections,csv,json,math,os,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p2e_b1_r1'))
from audit import check_trace
def read(p):return json.loads(Path(p).read_text())
def main():
    e=Path('evidence');p=e/'i2nav-b2';seq=os.environ['SEQUENCE'];lock=read(H/'lock.json')['i2nav_prior'][seq]
    r=read(e/'p2c2-report.json');q=read(e/'p2e-b1.json');s=read(p/'adapter_summary.json')
    out=dict(stage='P2-E-C1',sequence=seq,promotion=False,full_17_case_admission=False,checks={},errors={})
    def check(k,fn):
        try:out['checks'][k]=bool(fn())
        except Exception as ex:out['checks'][k]=False;out['errors'][k]=repr(ex)
    def old():
        out['original_failed_checks']=[k for k,v in r['checks'].items() if not v]
        # All six passed in B1; no exceptions for unsupported epochs.
        return q['pass'] and not out['original_failed_checks'] and r['association']['association_pass']
    def lifecycle():
        with (p/'gnss_admission_lifecycle.csv').open() as f:
            rows=[dict(event=x['event'],**{k:float(x[k]) for k in ('epoch','oldest','lo','hi')}) for x in csv.DictReader(f)]
        assert all(math.isfinite(x[k]) for x in rows for k in ('epoch','oldest','lo','hi'))
        received={int(x)/1e9 for x in (p/'gnss_received_ns.txt').read_text().splitlines()}
        t=float((p/'hf_local.tum').read_text().splitlines()[0].split()[0])
        l=check_trace(rows,s,t,received,{'prehistory_count':0});matched=set(l.pop('matched_epochs'))
        raw=[]
        for line in (p/'hf.log').open(errors='replace'):
            if 'HF_E2BR_ASSOC,OEM7_position,' in line:
                raw.append(float(line.split('HF_E2BR_ASSOC,OEM7_position,',1)[1].split(',')[0]))
        assert len(raw)==len(set(raw))==s['gnss_submitted'] and set(raw)<=matched
        out['lifecycle']=l;return True
    def counts():
        prior=lock['summary'];a=q['historical_accuracy']
        keys=('lio_received','lio_submitted','gnss_seen','gnss_rejected','gnss_waiting','gnss_admitted','gnss_matched','gnss_submitted')
        assert all(s[k]==prior[k] for k in keys),{k:[prior[k],s[k]] for k in keys if s[k]!=prior[k]}
        assert r['association']['counts']=={'LioAbsolute:buffered':prior['lio_submitted'],'OEM7_position:buffered':prior['gnss_submitted']}
        assert a['exact_sample_count'] and a['lio_symmetric_pass'] and a['hf_non_regression_pass']
        prev=lock['metrics'];out['metric_deltas_m']={x['arm']+'/'+x['metric']:x['value']-prev[x['arm']+'/'+x['metric']] for x in a['checks']}
        out['historical_accuracy']=a;out['strict_factors']=r['association'];return len(out['metric_deltas_m'])==6
    check('original_gates',old);check('all_admitted_epochs_terminal_and_factors_matched',lifecycle);check('same_B1_factor_counts_and_historical_accuracy',counts)
    out['pass']=all(out['checks'].values())
    # Compatibility filename consumed by immutable R3/R4 auditors; stage above is C1.
    (e/'p2e-b1-r1.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2));return 0 if out['pass'] else 2
if __name__=='__main__':sys.exit(main())
