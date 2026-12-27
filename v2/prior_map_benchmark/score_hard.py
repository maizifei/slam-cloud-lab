"""Verify matched D04 headers, recompute the clock report and retain the sparse trial evidence."""
from score import Path,json,sys,read,rows,write,MODES,np
from prepare import HERE
def main(root,out):
    d=read(root/'D04.json')
    assert d['audit_complete'] and not d['promotion'] and not d['formal_accuracy']
    pairs=rows(root/'header_pairs.csv')
    assert len(pairs)==5147
    ts=np.array([int(x['pc2_ns']) for x in pairs])
    assert np.all(np.diff(ts)>0)
    for column,key in [('gt_ns','points_to_reference'),('custom_ns','points_to_custom')]:
        values=[int(x[column]) for x in pairs if x[column]]
        delta=np.array([int(x[column])-int(x['pc2_ns']) for x in pairs if x[column]])
        assert np.all(np.diff(values)>0) and len(values)==d[key]['matched'] and np.max(abs(delta))<=1000000
        for tol,n in d[key]['counts_within_ns'].items():assert sum(abs(delta)<=int(tol))==n
    out.mkdir(exist_ok=True,parents=True)
    (out/'koide.json').write_text(json.dumps(d,indent=2)+'\n')
    print(d['points_to_reference'],d['points_to_custom'],d['custom_to_reference'])
    assert d['complete'] and d['binary_sha256']==read(HERE/'replay-request.json')['binary_sha256']
    q=d['query']
    assert q['used']+q['imu_gap']+q['timestamp_or_shape']+q['sparse']==q['candidates']
    valid={int(x['custom_ns']) for x in pairs[::20] if x['gt_ns'] and x['custom_ns'] and abs(int(x['gt_ns'])-int(x['custom_ns']))<=1_000_000}
    assert len(valid)==q['candidates']
    frames=rows(root/'D04.csv')
    assert len(frames)==q['used']*len(MODES)
    flags={};dst=[];times={}
    for m in MODES:
        group=[x for x in frames if x['mode']==m];meta=d['methods'][m]
        ts=[int(x['ns']) for x in group]
        if not flags:timeline=ts
        assert ts==sorted(set(ts))==timeline and set(ts)<=valid
        assert len(ts)==q['used']==meta['rows']
        acc,xy,z,ang,ms=[np.array([float(x[k]) for x in group]) for k in ('accepted','xy_m','z_m','angle_deg','wall_ms')]
        assert np.all(np.isfinite([acc,xy,z,ang,ms])) and all(int(x['finite']) for x in group)
        ok=(acc==1)&(xy<=.15)&(ang<=2)
        bad=(acc==1)&((xy>.3)|(ang>5))
        for k,v in [('accepted',acc),('correct',ok),('danger',bad)]:assert int(v.sum())==meta[k]
        assert np.allclose(np.percentile(ms,[50,95]),meta['wall_ms'],atol=1e-6,rtol=0)
        flags[m]=['G' if g else 'D' if b else 'A' if a else 'R' for g,b,a in zip(ok,bad,acc)]
        times[m]=ms
        def p95(v):return round(float(np.percentile(v[acc==1],95)),4) if acc.any() else ''
        dst.append(dict(mode=m,used=len(group),accepted=int(acc.sum()),correct=int(ok.sum()),danger=int(bad.sum()),
            accepted_bad_angle=int(((acc==1)&(ang>5)).sum()),accepted_bad_xy=int(((acc==1)&(xy>.30)).sum()),
            accepted_good_xyz_angle=int(((acc==1)&(np.hypot(xy,z)<=.15)&(ang<=2)).sum()),
            accepted_p95_xy_cm=p95(xy*100),accepted_p95_angle_deg=p95(ang),
            over_250_ms=int((ms>250).sum()),good_le250_ms=int((ok&(ms<=250)).sum()),
            accepted_wall_p95_ms=p95(ms),rejected_wall_p95_ms=round(float(np.percentile(ms[acc==0],95)),4) if (acc==0).any() else '',
            rejected_over_1000ms=int(((acc==0)&(ms>1000)).sum()),
            cpu_p95_ms=meta['cpu_ms'][1],rss_mib=meta['rss_peak_kib']/1024,
            wall_p50_ms=meta['wall_ms'][0],wall_p95_ms=meta['wall_ms'][1]))
    print(q)
    write(out/'koide_ms.csv',[dict(ns=t,**{m:f[i] for m,f in times.items()}) for i,t in enumerate(timeline)])
    write(out/'koide.csv',dst)
    write(out/'koide_flags.csv',[dict(ns=t,**{m:f[i] for m,f in flags.items()}) for i,t in enumerate(timeline)])
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
