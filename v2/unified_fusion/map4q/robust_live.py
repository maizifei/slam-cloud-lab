"""Controlled D07 map-only scheduling ablation using qualified radius
matcher, byte-exact M tape, same freeze, unchanged HF and deadlines."""
import collections as C,json,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4p'))
import live_radius as r
n=r.n;shared=r.shared
def verify(arm):
    z=n.read(arm/'M-SHARED.json');m=n.read(arm/'schedule-mode.json')['mode'];assert m in ('blackout','adaptive')
    assert all(n.sha(arm/k)==v for k,v in z['files'].items() if k not in ('adapter.yaml','feedback-mode.json','schedule-mode.json'))
    q=shared.p.fingerprint(shared.p.rows(arm/'bag'));assert q==n.read(arm/'bag-input.json') and shared.p.compact(q)==z['topics']
    assert n.read(arm/'feedback-mode.json')['mode']=='ack-then-hf'
    return m
def select(root,mode,out):
    assert mode in ('blackout','adaptive');r.select(root,out)
    # Explicit, sole additional input-manifest difference: preexisting
    # deterministic schedule mode. No map, sensor, anchor or HF parameter edit.
    n.write(out/'schedule-mode.json',dict(mode=mode));assert verify(out)==mode
    n.write(out/'schedule-ablation-binding.json',dict(mode=mode,original='full-rate',same_M_bag=True,
        allowed_input_manifest_changes=['adapter.yaml','feedback-mode.json','schedule-mode.json'],
        same_schedule_implementation=True,controlled_map_only=True,formal_accuracy=False,promotion=False))
def replay(arm,model,screen):
    mode=verify(arm)
    # Use unchanged Map-4P matcher binding and actual ROS producer.
    r.replay(arm,'candidate',model,screen)
    b=n.read(arm/'matcher-binding.json');b.update(same_deadline_and_schedule=False,same_deadline=True,
        same_schedule_implementation=True,controlled_schedule_mode=mode);n.write(arm/'matcher-binding.json',b)
    assert verify(arm)==mode
def audit(arm):
    mode=verify(arm)
    sys.path.insert(0,str(U/'map4m'))
    from mechanism import map_run
    q,_=map_run(arm,arm/'mechanism-audit');assert q['schedule_audit']['mode']==mode and q['gnss_absent']
    rows=[json.loads(l) for l in (arm/'run/producer.jsonl').open()]
    G=[x for x in rows if 'geometry' in x];extra=[x for x in G if x['geometry']['extra_attempted']]
    assert all(x['geometry']['original_guard_reason']=='support' for x in extra) and all(x['geometry']['split']['passed'] for x in extra if x['geometry']['reason']=='accepted')
    assert all(x['geometry']['reason']==x['geometry']['original_guard_reason'] for x in G if x['geometry']['original_guard_reason']!='support')
    n.write(arm/'schedule-ablation-audit.json',dict(stage='Map-4Q-D07-controlled-schedule-audit',mode=mode,
       attempts=len(G),extra_attempts=len(extra),extra_published=sum(x['reason']=='published' for x in extra),
       producer_dispositions=dict(C.Counter(x['reason'] for x in rows)),schedule=q['schedule_audit'],actual_map_factors=q['map_factors'],
       coverage=q['graph_coverage'],max_graph_outage_s=q['max_edge_inclusive_map_outage_s'],source_age_ms=q['source_age_ms'],compute_ms=q['compute_ms'],
       strict_association=q['strict_association_gate_pass'],formal_accuracy=False,promotion=False))
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='select':select(Path(a[0]),a[1],Path(a[2]))
    elif mode=='replay':replay(*map(Path,a))
    elif mode=='audit':audit(Path(a[0]))
    else:raise ValueError(mode)
