#!/usr/bin/env python3
"""Keep every R3 gate. Independently close every deferred LIO epoch."""
import collections,csv,json,math,os,sys
from pathlib import Path
def read(p):return json.loads(Path(p).read_text())
def close(rows,raw):
    queue=collections.deque();enqueued=[];released=[];skew=[];max_pending=0
    for r in rows:
        t,state,w=(float(r[k]) for k in ('observation_t','state_t','witness_t'))
        pending=int(r['pending']);assert all(math.isfinite(v) for v in (t,state,w))
        if r['event']=='enqueue':
            assert not enqueued or t>enqueued[-1]
            assert state<t or queue,('nonfuture enqueue',r)
            assert t-state<=.500001 and w==-1.
            queue.append(t);enqueued.append(t)
        else:
            assert r['event']=='release' and queue and queue.popleft()==t
            assert state>=t and w>=0 and abs(w-t)<=.025001 and state-t<=.500001
            assert raw[t]==1,('missing/duplicated accepted factor',t,raw[t])
            released.append(t);skew.append(state-t)
        assert len(queue)==pending and pending<=200
        max_pending=max(max_pending,pending)
    assert not queue and enqueued==released
    return dict(enqueued=len(enqueued),released=len(released),max_pending=max_pending,max_state_minus_epoch_s=max(skew,default=0.),epochs=released)
def main():
    e=Path('evidence');p=e/'i2nav-b2';seq=os.environ['SEQUENCE']
    out=dict(stage='P2-E-B1-R4',sequence=seq,promotion=False,full_17_case_admission=False,checks={},errors={})
    def check(k,fn):
        try:out['checks'][k]=bool(fn())
        except Exception as ex:out['checks'][k]=False;out['errors'][k]=repr(ex)
    def original():
        a=read(e/'p2e-b1-r3.json');out['r3_report']=a;return a['sequence']==seq and a['pass'] and all(a['checks'].values())
    def lifecycle():
        q=read(p/'adapter_summary.json');assert q['lio_pending_at_shutdown']==0
        raw=collections.Counter()
        for l in (p/'hf.log').open(errors='replace'):
            if l.startswith('HF_E2BR_ASSOC,LioAbsolute,'):
                a=l.strip().split(',');assert len(a)==7
                if a[-1]=='1':raw[float(a[2])]+=1
        assert sum(raw.values())==q['lio_submitted'] and all(n==1 for n in raw.values())
        with (p/'future_lio_gate.csv').open() as f:
            reader=csv.DictReader(f)
            assert reader.fieldnames==['event','observation_t','state_t','witness_t','pending']
            rows=list(reader)
        out['future_lio_lifecycle']=close(rows,raw)
        return True
    check('all_original_r3_gates',original)
    check('every_deferred_lio_epoch_released_once_with_real_key_witness_and_actual_strict_factor',lifecycle)
    out['pass']=all(out['checks'].values())
    (e/'p2e-b1-r4.json').write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out,indent=2));return 0 if out['pass'] else 2
if __name__=='__main__':sys.exit(main())
