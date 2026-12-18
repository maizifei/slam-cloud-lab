"""Verify actual HF graph buffer diagnostics in verbose CTest output."""
import json,math,sys
from pathlib import Path
source,out=map(Path,sys.argv[1:])
rows=[]
for line in source.read_text().splitlines():
    if 'HF_E3_YAW_FACTOR,' not in line:continue
    fields=line.split('HF_E3_YAW_FACTOR,',1)[1].split(',')
    assert len(fields)==8,fields
    status,t,keytime,dt,key,yaw,sigma,huber=fields
    rows.append(dict(status=status,t=float(t),keytime=float(keytime),dt=float(dt),key=int(key),yaw=float(yaw),sigma=float(sigma),huber=float(huber)))
from collections import Counter
counts=Counter(x['status'] for x in rows)
assert counts=={'association_rejected':5,'invalid':5,'buffered':1,'nonmonotonic':2,'buffer_rejected':1},counts
r=next(x for x in rows if x['status']=='buffered')
assert math.isclose(r['t'],1.151,abs_tol=1e-9) and abs(r['dt'])<=.025 and abs(r['dt']-(r['keytime']-r['t']))<1e-8
assert r['key']>0 and abs(r['yaw']-.1)<1e-12 and abs(r['sigma']-.02)<1e-12 and r['huber']==3.
assert 'E3 strict association/actual posterior PASS' in source.read_text()
# JSON evidence avoids non-finite rejected key times; all status counts retained.
result=dict(counts=dict(counts),buffered=r,all_pass=True)
out.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
