"""Native Map-3-E coverage/point-density experiment. Unchanged HF and tape."""
import json,sys
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map3c'))
import spatial
from coverage_geometry import prepare as materialize,verify
j=spatial.j;POLICY=spatial.POLICY
def prepare(o,prior,case):
    materialize(o,case);j.prepare(o,prior)
def replay(o,case):
    verify(o,case)
    assert not (o/'map-availability.json').exists() and not (o/'scheduler-config.json').exists()
    j.replay(o,POLICY)
def audit(o,case,baseline):
    r=verify(o,case);j.audit(o,POLICY)
    spatial.post_audit(o,case,baseline,r)
    z=j.p.read(o/'JOINT-report.json')
    z.update(stage='Map-3-E1',point_density_experiment=True,original_graph_gate_unchanged=True)
    j.p.write(o/'JOINT-report.json',z)
if __name__=='__main__':
    mode,o,*args=sys.argv[1:];o=Path(o)
    if mode=='prepare':prepare(o,Path(args[0]),args[1])
    elif mode=='replay':replay(o,args[0])
    else:assert mode=='audit';audit(o,args[0],Path(args[1]))
