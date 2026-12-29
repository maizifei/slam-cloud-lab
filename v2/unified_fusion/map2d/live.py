"""Run the frozen B1 native HF/ROS replay with an isolated experimental matcher."""
import json,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent;U=HERE.parent
from candidate import Models,solve,POLICIES,g
sys.path.insert(0,str(U/'map2b'))
import full_experiment as b
a=b.a;p=b.p
class MapProxy:
    def __init__(self,policy,arm):self.policy=policy;self.arm=arm
    def __getattr__(self,k):return getattr(g,k)
    def Map(self,path):
        m=Models(path,self.policy);p.write(self.arm/'map-model.json',m.stats());return m
def run(arm,policy):
    assert policy in POLICIES;original_g=a.g;original_estimate=a.estimate
    a.selftest()
    try:
        # Only replace the Python online matcher dependency, not ROS graph or
        # estimator binary. Existing receipt check runs before any mutation.
        a.g=MapProxy(policy,arm);a.estimate=solve
        b.replay(arm,'M-live-1')
    finally:
        a.g=original_g;a.estimate=original_estimate
def audit(arm,policy):
    b.audit(arm,'M-live-1')
    report=p.read(arm/'B1-report.json');r=p.read(arm/'report.json');s=p.read(arm/'map-model.json')
    assert s['policy']==policy and report['passed'] and r['integrity_pass']
    rows=[json.loads(l) for l in (arm/'run/producer.jsonl').open()]
    assert len(rows)==562 and len({x['source_ns'] for x in rows})==562
    routes={}
    for x in rows:
        if 'geometry' not in x:
            assert x['reason']=='pending_deadline';continue
        v=x['geometry'];assert v['policy']==policy
        k=v['route'];routes[k]=routes.get(k,0)+1
        if policy=='K12-K6-guard' and k=='K6-fallback':
            assert v['primary_reason']=='support'
            if x['reason']=='published':assert v['split']['passed']
        if x['reason']=='published':
            assert v['reason']=='accepted'
            assert v['fraction']>=.4 and v['plane_rms_m']<=.15 and v['correction_m']<=.5 and v['correction_rad']<=np.deg2rad(10)
            assert v['final_step_m']<=.02 and v['final_step_rad']<=.02
    report.update(stage='Map-2-C2',arm=policy,candidate_policy=policy,model=s,routes=routes,
        frozen_input_run=52500694524,matcher_only_change=True,source_truth_read=False,promotion=False)
    p.write(arm/'C2-report.json',report);(arm/'B1-report.json').unlink()
    print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':
    mode,arm,policy=sys.argv[1:];assert policy in POLICIES
    {'replay':run,'audit':audit}[mode](Path(arm),policy)
