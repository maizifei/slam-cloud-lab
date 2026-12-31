"""Use the existing real ROS M producer, changing only the Python matcher.
Control and candidate run the same signed HF binary, callbacks, feedback,
anchor, timing/deadline limits, map point set, and sensor CDR.
"""
import collections as C,sys,time
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4n'))
import m_shared as shared
sys.path.insert(0,str(U/'map4o'))
import normal_model as n
live=shared.live
def select(root,arm):shared.select(root,'ack-then-hf',arm)
def replay(arm,mode,model=None,screen=None):
    arm=arm.resolve();assert n.read(arm/'feedback-mode.json')['mode']=='ack-then-hf'
    assert live.GuardModels is n.GuardModels and live.solve_guard is n.solve_guard
    before=n.sha(Path(live.__file__).resolve())
    receipt=dict(stage='Map-4P-D07-live-matcher-binding',mode=mode,live_source_sha256=before,
       original_guard_sha256=n.sha(U/'map2e/guard.py'),radius_model_code_sha256=n.sha(U/'map4o/normal_model.py'),
       same_deadline_and_schedule=True,same_feedback_mode='ack-then-hf',reference_trajectory_absent=True,gnss=False,formal_accuracy=False,promotion=False)
    if mode=='control':
        n.write(arm/'matcher-binding.json',receipt);live.replay(arm);return
    assert mode=='candidate'
    q=n.read(screen/'report.json');name=q['next_diagnostic_candidate']
    assert q['stage']=='Map-4O-screen' and name in n.PAIRS and q['candidates'][name]['diagnostic_candidate'] and not q['promotion']
    rep=n.read(model/'report.json')
    assert rep['map_sha256']==n.sha(arm/'map.pcd')==n.read(arm/'anchor-plan.json')['map_sha256']
    receipt.update(chosen=name,screen_sha256=n.sha(screen/'report.json'),map_sha256=rep['map_sha256'],
        model_report_sha256=n.sha(model/'report.json'),model_member_sha256=rep['candidates'][name]['sha256'],
        old_accepted_pose_not_replaced=True,only_primary_and_fallback_support_reject_eligible=True)
    n.write(arm/'matcher-binding.json',receipt)
    factory0,solver0=live.GuardModels,live.solve_guard
    class Binding:
        def __init__(self,path):
            self.original,v=n.load(path,model);self.extension=v[name]
        def stats(self):return dict(original=self.original.stats(),extension=self.extension.map_stats,policy='guarded-radius-shadow-qualified')
    def solve(m,raw,seed):
        begin=time.monotonic_ns();T,s=solver0(m.original,raw,seed);mid=time.monotonic_ns()
        S,z=n.solve_extra(m.extension,raw,seed,(T,s));end=time.monotonic_ns()
        if T is not None:assert S is not None and np.array_equal(T,S)
        if s['reason']!='support':assert z['reason']==s['reason'] and not z['extra_attempted']
        if S is not None and z['extra_attempted']:assert s['primary_reason']=='support' and z['split']['passed']
        return S,dict(z,original_guard_reason=s['reason'],original_guard_route=s['route'],
            original_guard_compute_ms=(mid-begin)/1e6,extra_compute_ms=(end-mid)/1e6)
    live.GuardModels=Binding;live.solve_guard=solve
    try:live.replay(arm)
    finally:live.GuardModels=factory0;live.solve_guard=solver0
    assert n.sha(Path(live.__file__).resolve())==before

def audit(arm):
    shared.audit(arm);b=n.read(arm/'matcher-binding.json')
    rows=[__import__('json').loads(l) for l in (arm/'run/producer.jsonl').open()]
    G=[r for r in rows if 'geometry' in r];extra=[r for r in G if r['geometry'].get('extra_attempted',False)]
    if b['mode']=='candidate':
        assert all('original_guard_reason' in r['geometry'] for r in G)
        assert all(r['geometry']['original_guard_reason']=='support' for r in extra)
        assert all(not r['geometry']['extra_attempted'] and r['geometry']['reason']==r['geometry']['original_guard_reason']
                   for r in G if r['geometry']['original_guard_reason']!='support')
        assert all(r['geometry']['split']['passed'] for r in extra if r['geometry']['reason']=='accepted')
    else:assert b['mode']=='control' and not extra
    p=lambda vals:float(np.percentile(vals,95)) if vals else None
    n.write(arm/'matcher-audit.json',dict(mode=b['mode'],chosen=b.get('chosen'),attempts=len(G),extra_attempts=len(extra),
       extra_geometry_accepted=sum(r['geometry']['reason']=='accepted' for r in extra),
       extra_published=sum(r['reason']=='published' for r in extra),extra_deadline=sum(r['reason']=='deadline' for r in extra),
       extra_compute_p95_ms=p([r['geometry']['extra_compute_ms'] for r in extra]),extra_dispositions=dict(C.Counter(r['reason'] for r in extra)),
       original_guard_dispositions=dict(C.Counter(r['geometry'].get('original_guard_reason',r['geometry']['reason']) for r in G)),
       guard_and_deadline_unchanged=True,formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='select':select(*map(Path,a))
    elif mode=='audit':audit(Path(a[0]))
    elif mode=='control':replay(Path(a[0]),mode)
    elif mode=='candidate':replay(Path(a[0]),mode,Path(a[1]),Path(a[2]))
    else:raise ValueError(mode)
