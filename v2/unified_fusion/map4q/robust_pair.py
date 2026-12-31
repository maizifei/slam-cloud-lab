"""Independent real factor / slot / blackout reentry accounting. Never
treat intentionally suppressed scans as a numerical regression."""
import csv,json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4m'))
from mechanism import pair,read,write,sha,ns,match
def main(H,full,blackout,adaptive,out):
    out.mkdir(parents=True,exist_ok=True);a=full/'arm';Q=read(a/'bag-input.json');R={}
    for k,root in [('full-rate',full),('blackout',blackout),('adaptive',adaptive)]:
        arm=root/'arm';assert read(arm/'bag-input.json')==Q and sha(arm/'M-SHARED.json')==sha(a/'M-SHARED.json')
        assert all(sha(arm/f)==sha(a/f) for f in ('core.yaml','roster.json','anchor-plan.json','fixed-binding.json','feedback-mode.json','source-plan.json','lio-roster.json'))
        assert read(arm/'producer-callbacks.json')==read(a/'producer-callbacks.json')
        z=read(arm/'matcher-binding.json');b=read(a/'matcher-binding.json')
        assert all(z[f]==b[f] for f in ('live_source_sha256','original_guard_sha256','radius_model_code_sha256','chosen','model_report_sha256','model_member_sha256'))
        p=pair(H,root,out/k);r=read(out/k/'M-accounting/report.json');s=r['schedule_audit'];assert s['mode']==k and p['GNSS_factors']==0
        rows=[json.loads(l) for l in (arm/'run/producer.jsonl').open()];pub=[x for x in rows if x['reason']=='published']
        d=list(csv.DictReader((arm/'run/map_prior_decisions.csv').open()));assert len(d)==len(pub)
        match([x['source_ns'] for x in pub],[ns(x['epoch']) for x in d])
        ep=[x['source_ns'] for x,z in zip(pub,d) if z['event']=='submit'];assert len(ep)==p['map_factors']
        G=[x for x in rows if 'geometry' in x];assert len(G)==s['attempted']
        deadline=sum(x['reason'] in ('deadline','pending_deadline') for x in rows)
        R[k]=dict(pair=p,attempts=len(G),policy_skips=sum(x['reason']=='policy_skip' for x in rows),deadline=deadline,actual_map_factors=len(ep),
           coverage=r['graph_coverage'],coverage_of_attempts=len(ep)/len(G),admission_fraction=len(ep)/len(pub),
           graph_outage_s=r['max_edge_inclusive_map_outage_s'],hf_output_gap_s=r['hf_max_output_gap_s'],
           hf_max_position_step_m=r['hf_max_position_step_m'],total_matcher_ms=sum(x['compute_ms'] for x in G),compute_ms=r['compute_ms'],source_age_ms=r['source_age_ms'],
           schedule=s,strict_gate=p['H_strict_gate'] and p['M_strict_gate'])
    b=R['blackout'];x=R['adaptive'];f=R['full-rate'];s=b['schedule']
    # 30 s intentional blackout must have no submitted factor; reentry measured
    # separately; no relaxed timing, innovation or graph gates.
    gate=b['strict_gate'] and b['deadline']==0 and s['graph_factors_inside']==0 and s['controlled_reentry_observed'] and s['first_post_window_delay_s']<=5.
    ad=x['strict_gate'] and x['deadline']==0 and x['coverage']>=.75 and x['admission_fraction']>=.9 and x['attempts']<f['attempts'] and x['graph_outage_s']<=max(5.,f['graph_outage_s']+1.)
    z=dict(stage='Map-4Q-D07-schedule-paired',arms=R,controlled_blackout_recovery_gate=bool(gate),adaptive_diagnostic_gate=bool(ad),
        identical_sensor_CDR_and_binding=True,formal_accuracy=False,promotion=False)
    write(out/'report.json',z);print(json.dumps(z,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
