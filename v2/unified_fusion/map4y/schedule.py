"""Offline schedule feasibility/feedback dependency audit, not a live matching replay."""
import sys,json,collections
from pathlib import Path
import numpy as np
def read(p):return json.loads(p.read_text())
def main(tapes,timing,out):
    t=read(timing/'timing-report.json'); q=read(timing/'report.json'); s=read(tapes/'J050/source.json'); plan=read(tapes/'J050/map-plan.json')
    assert t['same_roster'] and not t['decision_seed_mismatch_epochs_ns'] and t['max_common_accepted_matrix_delta']==0
    assert q['map_sha256']==plan['map_sha256']
    rows=[r for r in q['rows'] if r['source_ns']>plan['approval_ns']];gt=[r['delivery_ns'] for r in s['gnss_rows']]
    assert len(q['rows'])==203 and len(gt)==3540 and gt==sorted(set(gt))
    results=[]
    for policy in ('dense','outage','hybrid20'):
      for multiplier,overhead in ((1,0),(1,50),(2,50),(4,50)):
        last=None;recover=None;last_request=None;idx=0;busy_until=0;done={plan['bootstrap_ns']:plan['approval_ns']};counts=collections.Counter();ages=[]
        for r in rows:
            stamp=r['source_ns'];arrival=stamp # optimistic zero scan transport, explicitly modeled
            while idx<len(gt) and gt[idx]<=arrival:
              if last is not None and gt[idx]-last>=2_000_000_000:recover=gt[idx]
              last=gt[idx];idx+=1
            stale=last is None or arrival-last>=2_000_000_000
            hold=recover is not None and arrival-recover<=5_000_000_000
            periodic=last_request is None or arrival-last_request>=20_000_000_000
            select=policy=='dense' or stale or hold or (policy=='hybrid20' and periodic)
            if not select:counts['policy_skip']+=1;continue
            if arrival<busy_until:counts['busy_drop']+=1;continue
            last_request=arrival
            finish=arrival+round((r['wall_ms']*multiplier+overhead)*1e6);busy_until=finish
            counts['scheduled']+=1;age=(finish-stamp)/1e6;ages.append(age)
            if age>200:counts['over_200ms']+=1
            if age>500:counts['over_500ms']+=1
            # Audit dependency, do not pretend archived feedback remains unchanged when skipping a seed.
            dep=r['seed_from_accepted_ns']
            valid=dep is None or (dep in done and done[dep]<=arrival)
            if not valid:counts['archived_seed_not_available']+=1
            if valid and r['independent_split_pass'] and age<=200:
              done[stamp]=finish;counts['archived_accepted_dependency_intact']+=1
        assert counts['scheduled']+counts['busy_drop']+counts['policy_skip']==len(rows)
        results.append(dict(policy=policy,compute_multiplier=multiplier,synthetic_overhead_ms=overhead,**counts,age_p95_ms=float(np.percentile(ages,95)) if ages else None))
    out.mkdir(parents=True,exist_ok=True);r=dict(stage='Map-4Z-A-schedule-preflight',attempts_after_approval=len(rows),clock='scan source epoch optimistic arrival; GNSS uses actual recorded delivery',one_worker_busy_drop=True,deadline_ms=200,additional_500ms_check=True,results=results,archived_seed_dependency_only=True,match_recompute_required=True,live_ros=False,formal_accuracy=False,promotion=False)
    (out/'schedule-report.json').write_text(json.dumps(r,indent=2)+'\n');print(r,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
