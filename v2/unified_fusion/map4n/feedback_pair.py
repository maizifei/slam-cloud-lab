"""Independent comparison of two actual 1x M replays, and same-tape H control.
No reference track, no accuracy claim or policy promotion."""
import collections as C,json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4m'))
from mechanism import pair,read,write,sha
def lines(p):return [json.loads(x) for x in p.open()]
def main(H,old,ack,hf,out):
    out.mkdir(parents=True,exist_ok=True)
    a,b,o=[x/'arm' for x in (ack,hf,old)]
    assert sha(a/'M-SHARED.json')==sha(b/'M-SHARED.json')
    assert read(a/'bag-input.json')==read(b/'bag-input.json')
    for f in ('anchor-plan.json','roster.json','fixed-binding.json','core.yaml','shared-tape.json','lio-roster.json','source-plan.json'):
        assert sha(a/f)==sha(b/f)==sha(o/f),f
    assert read(a/'producer-callbacks.json')==read(b/'producer-callbacks.json')
    assert read(a/'feedback-mode.json')['mode']=='ack-then-hf' and read(b/'feedback-mode.json')['mode']=='hf-always'
    P={}
    for n,path in [('ack-then-hf',ack),('hf-always',hf)]:
        ar=path/'arm';p=pair(H,path,out/n)
        rep=read(out/n/'M-accounting/report.json')
        assert rep['gnss_absent'] and rep['reference_trajectory_absent'] and rep['schedule_audit']['mode']=='full-rate'
        rows=lines(ar/'run/producer.jsonl')
        assert all(r['feedback_seed']['mode']==n for r in rows if 'feedback_seed' in r)
        P[n]=dict(pair=p,strict_gate=p['H_strict_gate'] and p['M_strict_gate'],map_factors=p['map_factors'],
          graph_coverage=rep['graph_coverage'],outage_s=rep['max_edge_inclusive_map_outage_s'],tail_outage_s=rep['last_map_outage_s'],
          coverage_screen_pass=rep['coverage_screen_pass'],quality=rep['geometry_dispositions'],producer_dispositions=rep['producer_dispositions'],
          seed_counts=rep['feedback_audit']['seed_counts'],compute_ms=rep['compute_ms'],source_age_ms=rep['source_age_ms'])
    r0=lines(o/'run/producer.jsonl');r1=lines(a/'run/producer.jsonl');r2=lines(b/'run/producer.jsonl')
    assert sorted(x['source_ns'] for x in r0)==sorted(x['source_ns'] for x in r1)==sorted(x['source_ns'] for x in r2)
    def published(v):return {x['source_ns'] for x in v if x['reason']=='published'}
    def compare(x,y):
        u,v=published(x),published(y)
        return dict(a=len(u),b=len(v),intersection=len(u&v),a_only=len(u-v),b_only=len(v-u),jaccard=len(u&v)/len(u|v) if u|v else None)
    rep=dict(stage='Map-4N-D07-feedback-comparison',same_all_topic_CDR_current_arms=True,same_callback_roster=True,same_map_anchor=True,
        same_full_rate=True,strict_gate_both=all(x['strict_gate'] for x in P.values()),arms=P,
        old_ack_repeatability=compare(r0,r1),ack_vs_hf=compare(r1,r2),prior_all_topic_CDR_equality=read(a/'M-SHARED.json')['prior_all_topic_CDR_equal'],
        no_policy_promotion=True,diagnostic_only=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',rep);print(json.dumps(rep,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
