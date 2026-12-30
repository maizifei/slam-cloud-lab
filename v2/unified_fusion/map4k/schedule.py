"""Source-time deterministic compute scheduling using observed graph admissions.
Blackout is a controlled producer experiment; sensor input and HF stay unchanged.
"""
import collections,csv,json
from pathlib import Path
ACTIVE=3_000_000_000
RETRY=5_000_000_000
BLACKOUT_START=20_000_000_000
BLACKOUT_END=50_000_000_000
class Schedule:
    def __init__(self,mode,boot):
        assert mode in ('adaptive','blackout','full-rate')
        self.mode=mode;self.boot=boot;self.last_attempt=None
    def choose(self,t,ack):
        assert t>=self.boot and (ack is None or ack<t)
        age=t-self.boot if ack is None else t-ack
        elapsed=t-self.boot
        if self.mode=='blackout':
            reason='controlled_blackout' if BLACKOUT_START<=elapsed<BLACKOUT_END else 'full_rate'
        elif self.mode=='full-rate':reason='full_rate'
        elif age<=ACTIVE:reason='fresh_graph_or_bootstrap'
        elif self.last_attempt is None or t-self.last_attempt>=RETRY:reason='stale_probe'
        else:reason='stale_backoff'
        allowed=reason not in ('controlled_blackout','stale_backoff')
        info=dict(mode=self.mode,reason=reason,last_admitted_ns=ack,admitted_age_ns=age,previous_attempt_ns=self.last_attempt)
        if allowed:self.last_attempt=t
        return allowed,info
def audit(out,rows,boot,epochs):
    mode=json.loads((out/'schedule-mode.json').read_text())['mode'];sch=Schedule(mode,boot)
    seq=[x for x in rows if 'schedule' in x];seq.sort(key=lambda x:x['source_ns'])
    # Match every referenced admission to an actual submit receipt and the previous producer output.
    from feedback import ns,sha_line
    lines=(out/'run/map_prior_decisions.csv').read_text().splitlines()
    submits={sha_line(s):x for s,x in zip(lines[1:],csv.DictReader(lines)) if x['event']=='submit'}
    pub={x['source_ns']:x for x in rows if x['reason']=='published'}
    counts=collections.Counter()
    for x in seq:
        t=x['source_ns'];a=x['schedule'];ack=a['last_admitted_ns'];z=x['schedule_ack']
        if ack is None:assert z is None
        else:
            r=submits[z['line_sha256']]
            assert abs(ns(r['epoch'])-ack)<=1000 and ns(r['process_state'])==z['process_ns']<=t
            assert pub[ack]['decision_monotonic_ns']<=z['observed_mono_ns']<=x['schedule_select_mono_ns']
        allowed,expected=sch.choose(t,ack);assert expected==a and allowed==('geometry' in x)
        assert allowed or x['reason']=='policy_skip';counts[a['reason']]+=1
    # Pending deadline is an explicit disposition, not counted as a policy skip.
    assert len(seq)+sum(x['reason']=='pending_deadline' for x in rows)==len(rows)
    before=[t for t in epochs if t<boot+BLACKOUT_START];after=[t for t in epochs if t>=boot+BLACKOUT_END]
    inside=[t for t in epochs if boot+BLACKOUT_START<=t<boot+BLACKOUT_END]
    if mode=='blackout':
        assert not inside and counts['controlled_blackout']>0
    return dict(mode=mode,counts=dict(counts),attempted=sum('geometry' in x for x in rows),candidate_total=len(rows),
      attempt_fraction=sum('geometry' in x for x in rows)/len(rows),graph_ack_receipts_verified=True,
      controlled_window_ns=[boot+BLACKOUT_START,boot+BLACKOUT_END] if mode=='blackout' else None,
      graph_factors_before=len(before),graph_factors_inside=len(inside),graph_factors_after=len(after),
      first_post_window_delay_s=(after[0]-boot-BLACKOUT_END)/1e9 if after else None,
      controlled_reentry_observed=bool(before and after) if mode=='blackout' else None,
      natural_outage_recovered=False,promotion=False)

