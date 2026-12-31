"""Recompute actual control/candidate versus same-sensor H receipts.
No GT used: this is a diagnostic coverage gate, not an accuracy verdict."""
import csv,json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4m'))
from mechanism import pair,read,write,sha,ns,match

def lines(p):return [json.loads(l) for l in p.open()]
def audit(H,control,candidate,screen,out):
    out.mkdir(parents=True,exist_ok=True);a,b=(x/'arm' for x in (control,candidate))
    assert read(a/'bag-input.json')==read(b/'bag-input.json') and sha(a/'M-SHARED.json')==sha(b/'M-SHARED.json')
    assert all(sha(a/k)==sha(b/k) for k in ('core.yaml','roster.json','anchor-plan.json','fixed-binding.json','feedback-mode.json','schedule-mode.json','source-plan.json','lio-roster.json'))
    assert read(a/'producer-callbacks.json')==read(b/'producer-callbacks.json')
    u,v=[read(x/'matcher-binding.json') for x in (a,b)];q=read(screen/'report.json')
    assert u['mode']=='control' and v['mode']=='candidate' and v['chosen']==q['next_diagnostic_candidate'] and v['screen_sha256']==sha(screen/'report.json')
    assert all(u[k]==v[k] for k in ('live_source_sha256','original_guard_sha256','radius_model_code_sha256','same_feedback_mode','same_deadline_and_schedule'))
    G={};epochs={}
    for label,root in [('control',control),('candidate',candidate)]:
        arm=root/'arm';p=pair(H,root,out/label);rep=read(out/label/'M-accounting/report.json');rows=lines(arm/'run/producer.jsonl')
        pub=[x for x in rows if x['reason']=='published'];dec=list(csv.DictReader((arm/'run/map_prior_decisions.csv').open()))
        assert len(pub)==len(dec);match([x['source_ns'] for x in pub],[ns(x['epoch']) for x in dec])
        admitted={x['source_ns'] for x,z in zip(pub,dec) if z['event']=='submit'}
        extra_factor={x['source_ns'] for x,z in zip(pub,dec) if z['event']=='submit' and x['geometry'].get('extra_attempted')}
        assert len(admitted)==p['map_factors']==rep['map_factors'] and p['GNSS_factors']==0
        G[label]=dict(pair=p,map_factors=len(admitted),published_count=len(pub),extra_actual_map_factors=len(extra_factor),
            producer_dispositions=rep['producer_dispositions'],actual_graph_coverage=rep['graph_coverage'],coverage_screen_pass=rep['coverage_screen_pass'],
            graph_outage_s=rep['max_edge_inclusive_map_outage_s'],compute_ms=rep['compute_ms'],source_age_ms=rep['source_age_ms'],
            map_event_counts=rep['map_event_counts'],matcher=read(arm/'matcher-audit.json'),strict_gate=p['H_strict_gate'] and p['M_strict_gate'])
        epochs[label]=admitted
    A,B=G['control'],G['candidate'];u,v=epochs['control'],epochs['candidate']
    gate=all(x['strict_gate'] for x in G.values()) and B['coverage_screen_pass'] and B['map_factors']>A['map_factors'] and B['graph_outage_s']<A['graph_outage_s']
    report=dict(stage='Map-4P-D07-live-radius-pair',arms=G,selected_candidate=q['next_diagnostic_candidate'],
        admitted_set=dict(intersection=len(u&v),control_only=len(u-v),candidate_only=len(v-u),jaccard=len(u&v)/len(u|v) if u|v else None),
        diagnostic_live_coverage_gate_pass=gate,actual_candidate_extra_factors=B['extra_actual_map_factors'],
        same_byte_exact_M_tape=True,strict_timing_and_graph_accounting=True,no_accuracy_claim=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':audit(*map(Path,sys.argv[1:]))
