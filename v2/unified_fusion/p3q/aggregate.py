import json,sys
from pathlib import Path
def main(root,out):
    p=Path(root);r=[json.loads((p/('p3q-'+k)/(k+'-diagnostic.json')).read_text()) for k in ('native','i2nav')]
    assert all(x['diagnostic_only'] and not x['causality_claim'] for x in r)
    a=[c for x in r for c in x['cases']]
    assert len(a)==19 and len({c['sequence'] for c in a})==17
    a.sort(key=lambda c:c['peak']['correction_m'],reverse=True)
    v=dict(stage='P3-Q',invocations=19,sequences=17,diagnostic_only=True,production_continuity_gate=False,causality_claim=False,ranking=a)
    Path(out).write_text(json.dumps(v,indent=2,allow_nan=False)+'\n')
    for c in a[:8]:print(c['sequence'],c['invocation'],c['peak']['correction_m'],c['peak']['odom_step_m'])
if __name__=='__main__':main(*sys.argv[1:])
