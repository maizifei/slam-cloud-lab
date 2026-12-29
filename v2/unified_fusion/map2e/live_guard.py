"""Run the isolated guard using the exact prior live ROS2 replay and HF audit."""
import json,sys
from pathlib import Path
import numpy as np
from guard import GuardModels,solve_guard,POLICY,g
# guard adds the original map2d module path; do not mutate original source.
import live as previous
b=previous.b;a=b.a;p=b.p
class Proxy:
    def __init__(self,arm):self.arm=arm
    def __getattr__(self,k):return getattr(g,k)
    def Map(self,path):
        m=GuardModels(path);p.write(self.arm/'map-model.json',m.stats());return m
def replay(arm):
    original_g=a.g;original_estimate=a.estimate;a.selftest()
    try:
        a.g=Proxy(arm);a.estimate=solve_guard;b.replay(arm,'M-live-1')
    finally:a.g=original_g;a.estimate=original_estimate
def audit(arm):
    previous.audit(arm,POLICY)
    report=p.read(arm/'C2-report.json')
    rows=[json.loads(l) for l in (arm/'run/producer.jsonl').open()]
    for x in rows:
        if 'geometry' not in x:continue
        v=x['geometry']
        if v['route']=='MS-fallback':
            assert v['primary_reason']=='support'
            if x['reason']=='published':assert v['split']['passed']
        else:
            assert v['route']=='K12' and v['reason']==v['primary_reason']
    report.update(stage='Map-2-C2-A-R1',original_k12_accepted_poses_retained=True,rank_and_other_primary_rejects_not_bypassed=True)
    p.write(arm/'C2-report.json',report);print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':{'replay':replay,'audit':audit}[sys.argv[1]](Path(sys.argv[2]))
