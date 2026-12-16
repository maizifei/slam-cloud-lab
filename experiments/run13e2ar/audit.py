"""Diagnose state availability / gaps without accepting out-of-gate factors."""
import sys,json,sqlite3,hashlib,math,re,bisect,struct
from pathlib import Path
def dump(out,d):
    Path(out).write_text(json.dumps(d,indent=2,allow_nan=False));print(json.dumps(d,indent=2,allow_nan=False))
def input_audit(bag,out):
    dbs=list(Path(bag).glob('*.db3'));assert len(dbs)==1
    with sqlite3.connect(f'file:{dbs[0]}?mode=ro',uri=True) as c:
        h=hashlib.sha256(); counts={}; imu=[]; last={}
        for name,typ,t,b in c.execute('SELECT t.name,t.type,m.timestamp,m.data FROM messages m JOIN topics t ON m.topic_id=t.id ORDER BY m.timestamp,t.name,m.id'):
            for x in (name.encode(),typ.encode(),struct.pack('>q',t),b):h.update(struct.pack('>Q',len(x)));h.update(x)
            counts[name]=counts.get(name,0)+1
            if name=='/livox/imu':
                if name in last:imu.append(t-last[name])
                last[name]=t
        assert imu and min(imu)>=0
        imu.sort()
        dump(out,dict(logical_sha256=h.hexdigest(),counts=counts,imu_bag_timestamp_intervals_ms=dict(max=imu[-1]/1e6,p99=imu[int(.99*len(imu))]/1e6,over_10ms=sum(x>10e6 for x in imu))))
def compare(a,b):
    x=json.loads(Path(a).read_text());y=json.loads(Path(b).read_text())
    assert x==y,'Input audit differs from original E2A'
    print('Original E2A input audit matches exactly (not a message-level proof across runs).')
def analyze(d):
    import yaml
    p=yaml.safe_load((d/'adapter_params.yaml').read_text())['/rtk_hf_estimator']['ros__parameters']['adapter']
    events=[]; keys={}; counts={}; bad=[]; lastdev=None
    for line in (d/'hf.log').open():
        if line.startswith('HF_C3_KEY,'):
            a=line.strip().split(',');k=int(a[2]);t=float(a[5])
            if k>>56==120 and t>0:keys.setdefault(k,t)
        m=re.search(r'is ([\d.]+) ms, being larger than admissible deviation of ([\d.]+) ms',line)
        if m:lastdev=float(m[1]),float(m[2])
        if 'HF_DIAG_FACTOR,' not in line:continue
        name,t,status,*tail=line.strip().split('HF_DIAG_FACTOR,')[-1].split(',')
        t=float(t)
        n=counts.setdefault(name,dict(buffered=0,association_rejected=0,buffer_rejected=0))
        if status not in n:raise ValueError(status)
        n[status]+=1
        if status=='buffered':
            dt=float(tail[1])
            if not math.isfinite(dt) or abs(dt)>0.0250001:bad.append(dict(name=name,t=t,delta_s=dt if math.isfinite(dt) else None))
        else:
            events.append(dict(name=name,t=t,status=status,logged_deviation_ms=lastdev[0] if lastdev else None,logged_gate_ms=lastdev[1] if lastdev else None))
        lastdev=None
    ks=sorted(keys.values());assert ks and counts
    for e in events:
        t=e['t'];i=bisect.bisect_left(ks,t); before=(ks[i-1]-t)*1000 if i else None;after=(ks[i]-t)*1000 if i<len(ks) else None
        e.update(previous_state_delta_ms=before,next_state_delta_ms=after,posthoc_within_25ms=any(abs(x)<=25.0001 for x in (before,after) if x is not None))
    return dict(delay_s=p.get('factor_delay_s',0.),counts=counts,buffered_outside_25ms=bad,rejected=events,graph_state_count=len(ks),max_state_interval_ms=max(b-a for a,b in zip(ks,ks[1:]))*1000)
if __name__=='__main__':
    mode,a,b=sys.argv[1:]
    if mode=='input':input_audit(a,b)
    elif mode=='compare':compare(a,b)
    elif mode=='results':
        d={v:analyze(Path(a)/v) for v in ('A00','A10','A01','A11')}
        passed=all(x['delay_s']==.08 and not x['rejected'] and not x['buffered_outside_25ms'] for x in d.values())
        dump(b,dict(variants=d,strict_pass=passed))
        assert passed,'association audit failed, evidence retained'
    else:raise ValueError(mode)
