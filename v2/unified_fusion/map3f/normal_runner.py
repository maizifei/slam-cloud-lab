"""Native always-on normal-priority candidate; exact source and runtime gates."""
import json,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map3c'))
import spatial
from normal_retention import prepare as materialize,verify,CASE
j=spatial.j;p=j.p;POLICY=spatial.POLICY
def prepare(o,prior,case):
    assert case==CASE;materialize(o);j.prepare(o,prior)
def replay(o,case):
    assert case==CASE;verify(o)
    assert not (o/'map-availability.json').exists() and not (o/'scheduler-config.json').exists()
    j.replay(o,POLICY)
def audit(o,case,baseline):
    assert case==CASE;r=verify(o);j.audit(o,POLICY);spatial.post_audit(o,case,baseline,r)
    z=p.read(o/'JOINT-report.json')
    expected=json.loads((H/'PATCH_PREFLIGHT.json').read_text())['models'][CASE]['model']
    assert z['spatial_diagnostic']['matching_model']['selected_map_model']==expected
    z.update(stage='Map-3-F4',point_density_experiment=True,source_normal_priority=True,original_graph_gate_unchanged=True)
    p.write(o/'JOINT-report.json',z)
if __name__=='__main__':
    mode,o,*a=sys.argv[1:];o=Path(o)
    if mode=='prepare':prepare(o,Path(a[0]),a[1])
    elif mode=='replay':replay(o,a[0])
    else:assert mode=='audit';audit(o,a[0],Path(a[1]))
