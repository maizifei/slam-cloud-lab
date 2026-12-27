"""Independent proof of queued observation identity, key witness and actual strict buffer."""
import csv,json,collections
from pathlib import Path
p=Path('evidence/i2nav-b2')
rows=list(csv.DictReader((p/'startup_lio_gate.csv').open()))
s=json.loads((p/'adapter_summary.json').read_text())
a=[float(r['observation_t']) for r in rows if r['event']=='enqueue']
b=[r for r in rows if r['event']=='release']
bt=[float(r['observation_t']) for r in b]
assert a and a==bt and len(a)==len(set(a))==s['startup_lio_enqueued']==s['startup_lio_released']
assert s['startup_lio_finished'] and s['lio_pending_at_shutdown']==0
assert len(rows)==2*len(a)
actual=collections.Counter()
for line in (p/'hf.log').open(errors='replace'):
    if 'HF_DIAG_FACTOR,LioAbsolute,' in line:
        r=line.split('HF_DIAG_FACTOR,',1)[1].strip().split(',')
        if r[2]=='buffered':actual[round(float(r[1])*1e6)]+=1
for r in b:
    t,st,w,k,prev=map(float,(r['observation_t'],r['state_t'],r['witness_t'],r['key_t'],r['previous_key_t']))
    assert st>=t and w in (k,prev) and abs(w-t)<=.025000001 and int(r['key_id'])>int(r['previous_key_id'])
    assert actual[round(t*1e6)]==1
q=dict(pass_startup=True,queued=len(a),released=len(b),actual_buffered=len(b),witnesses=b,first_observation_t=a[0],max_sensor_wait_s=max(float(r['state_t'])-float(r['observation_t']) for r in b),pending_at_shutdown=s['lio_pending_at_shutdown'],scope='startup only, native HF still authoritative',promotion=False)
Path('evidence/p2e-startup.json').write_text(json.dumps(q,indent=2)+'\n')
print(json.dumps(q,indent=2))
