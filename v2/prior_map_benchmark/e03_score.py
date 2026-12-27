"""Score E03 results from archive receipts. No absolute pose or raw cloud serialization."""
from pathlib import Path
from collections import defaultdict
import csv,hashlib,json,math,sys,statistics
import numpy as np
from e03_sweep import grid,AXES,SPEC,bracket as full_bracket
from prepare import digest,read,HERE
MODES=SPEC['modes']
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def write(p,seq):
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(seq[0]));w.writeheader();w.writerows(seq)
def n(r,k):return int(r[k])
def f(r,k):return float(r[k])
def full_good(r):return int(math.hypot(f(r,'xy_m'),f(r,'z_m'))<=.15 and f(r,'angle_deg')<=2)
def full_bad(r):return int(math.hypot(f(r,'xy_m'),f(r,'z_m'))>.30 or f(r,'angle_deg')>5)
def sg(r):return n(r,'finite')*n(r,'converged')*full_good(r)
def pg(r):return n(r,'quality')*n(r,'geometry')*full_good(r)
def ag(r):return n(r,'accepted')*full_good(r)
def ad(r):return n(r,'accepted')*full_bad(r)
def rank_groups(r):
    groups=defaultdict(list)
    for x in r:groups[x['case']].append(x)
    return groups
def summarize(ds,m,phase,case,rs,zero):
    true=[r for r in rs if r['ns'] in zero]
    def qt(k):return round(float(np.percentile([f(r,k) for r in rs],95)),7)
    def sums(fun):return sum(fun(r) for r in rs)
    return dict(dataset=ds,mode=m,phase=phase,case=case,axis=rs[0]['axis'],magnitude=rs[0]['magnitude'],
        n=len(rs),solver_good_3d=sums(sg),geometry_good_3d=sums(pg),prior_rejected_good_3d=sums(lambda r:pg(r)*(1-n(r,'prior'))),
        accepted_3d=sums(ag),danger_3d=sums(ad),accepted=sums(lambda r:n(r,'accepted')),
        accepted_xy=sums(lambda r:n(r,'correct')),danger_xy=sums(lambda r:n(r,'danger')),zero_solver_good=len(true),
        retained_solver_good_3d=sum(sg(r) for r in true),coarse_ok=sums(lambda r:n(r,'coarse_ok')),
        correct_250ms=sums(lambda r:ag(r) and f(r,'wall_ms')<=250),timeout_250ms=sums(lambda r:f(r,'wall_ms')>250),
        wall_p95_ms=qt('wall_ms'),cpu_p95_ms=qt('cpu_ms'),fit_p95_ms=qt('fit_ms'),
        accepted_p95_xyz_cm=round(float(np.percentile([100*math.hypot(f(r,'xy_m'),f(r,'z_m')) for r in rs if n(r,'accepted')],95)),5) if any(n(r,'accepted') for r in rs) else '',
        accepted_p95_angle_deg=round(float(np.percentile([f(r,'angle_deg') for r in rs if n(r,'accepted')],95)),5) if any(n(r,'accepted') for r in rs) else '')
def main(root,prior,fixtures,out,datasets):
    report=[];boundaries=[];summary=[];evidence=[];all_rows=[];adapt=[]
    out.mkdir(exist_ok=True,parents=True)
    for ds in datasets:
        lock=read(fixtures/ds/'fixture/lock.json');refpath=fixtures/ds/'reference/reference.json'
        screen_ns={v['ns'] for v in lock['frames'] if v['split']=='screen'}
        reserve_ns={v['ns'] for v in lock['frames'] if v['split']=='reserve'}
        assert len(screen_ns)==24 and len(reserve_ns)==8 and not screen_ns&reserve_ns
        old=rows(prior/ds/(ds+'.csv'));oldidx={(r['mode'],r['ns']):r for r in old}
        for m in MODES:
            d=root/ds/m;meta=read(d/'receipt.json')
            assert meta['dataset']==ds and meta['mode']==m and meta['complete'] and not meta['promotion'] and not meta['formal_accuracy']
            assert meta['fixture_lock_sha256']==digest(fixtures/ds/'fixture/lock.json')
            assert meta['reference_sha256']==digest(refpath) and meta['map_sha256']==lock['map_sha256']
            phases={}
            for phase,ids in [('screen',screen_ns),('reserve',reserve_ns)]:
                path=d/(phase+'.csv')
                assert digest(path)==meta[phase]['csv_sha256']
                rr=rows(path);assert len(rr)==meta[phase]['rows']
                groups=rank_groups(rr);assert all({x['ns'] for x in v}==ids and len(v)==len(ids) for v in groups.values())
                if phase=='screen':assert set(groups)=={x[0] for x in grid()}
                else:assert 'zero' in groups
                for r in rr:
                    assert n(r,'good_xyz_angle')==ag(r) and n(r,'accepted')==n(r,'quality')*n(r,'geometry')*n(r,'prior')
                    assert n(r,'correct')==n(r,'accepted')*int(f(r,'xy_m')<=.15 and f(r,'angle_deg')<=2)
                    r.update(dataset=ds,mode=m,phase=phase)
                zero={x['ns'] for x in groups['zero'] if sg(x)}
                for case,g in groups.items():summary.append(summarize(ds,m,phase,case,g,zero))
                all_rows.extend(rr);phases[phase]=groups
            if m in ('K1','K2','K3','K4'):
                diffs=[]
                for r in phases['screen']['e02']:
                    prev=oldidx[m,r['ns']]
                    assert int(prev['accepted'])==n(r,'accepted')
                    diffs.append([abs(f(r,k)-f(prev,k)) for k in ('xy_m','z_m','angle_deg')])
                worst=np.max(diffs,axis=0)
                assert np.max(worst)<1e-5,(ds,m,worst)
                report.append(dict(dataset=ds,mode=m,matched=24,max_xy_m=float(worst[0]),max_z_m=float(worst[1]),max_angle_deg=float(worst[2])))
            # Full pose conditional raw boundary. Report separately absolute gate pass and prior-only rejection.
            sc=phases['screen'];rz=phases['reserve'];zero={r['ns'] for r in sc['zero'] if sg(r)}
            tmp=[r for g in sc.values() for r in g]
            corrected,cases=full_bracket(tmp)
            expected={v[0] for v in cases}
            if not expected<=set(rz):adapt.append(dict(dataset=ds,mode=m,required=sorted(expected-set(rz)),existing=sorted(rz),brackets=corrected))
            for axis,levels in AXES.items():
                sequence=[0]+levels
                rates=[];absolute=0.0 if sum(ag(r) for r in sc['zero'])>=20 and sum(ad(r) for r in sc['zero'])==0 else None
                contiguous=absolute is not None
                for value in sequence:
                    key='zero' if value==0 else axis+'_'+format(value,'.8g').replace('.','p')
                    a=sc[key]
                    raw=sum(sg(r) for r in a if r['ns'] in zero)/len(zero) if zero else None
                    good=sum(ag(r) for r in a);bad=sum(ad(r) for r in a)
                    if value and contiguous and good>=20 and bad==0:absolute=value
                    elif value:contiguous=False
                    rates.append([value,raw,good,bad])
                interval=corrected[axis]['interval'];rv=[]
                if interval:
                    for v in interval:
                        key='zero' if v==0 else axis+'_'+format(v,'.8g').replace('.','p')
                        if key not in rz:continue
                        z={r['ns'] for r in rz['zero'] if sg(r)}
                        rr=rz[key]
                        rv.append(dict(level=v,n=len(rr),zero_good=len(z),retained=sum(sg(r) for r in rr if r['ns'] in z),accepted=sum(ag(r) for r in rr),danger=sum(ad(r) for r in rr)))
                boundaries.append(dict(dataset=ds,mode=m,axis=axis,screen_zero_solver_good=len(zero),absolute_safe_tested_prefix=absolute,
                    conditional_raw_bracket=interval,screen_rates=rates,reserve=rv,unresolved_reserve=bool(interval and len(rv)!=3)))
            evidence.append(meta)
    write(out/'cells.csv',summary)
    write(out/'witness.csv',report)
    (out/'boundaries.json').write_text(json.dumps(boundaries,indent=2)+'\n')
    (out/'refinement_needed.json').write_text(json.dumps(adapt,indent=2)+'\n')
    (out/'receipts.json').write_text(json.dumps(evidence,indent=2)+'\n')
    # Compact paired flags for all queries, preserve raw per-row measures in time-limited Actions artifacts.
    # Codes: A actual safe correct 3D, D large error accepted, G geometrically qualified but prior rejected and correct, S solver-correct, R remaining.
    flags=[dict(dataset=r['dataset'],mode=r['mode'],phase=r['phase'],ns=r['ns'],case=r['case'],
                flag='A' if ag(r) else 'D' if ad(r) else 'G' if pg(r) and not n(r,'prior') else 'S' if sg(r) else 'R',
                accepted=n(r,'accepted'),solver_good=sg(r),quality_good=pg(r),prior=n(r,'prior'),correct_250ms=int(ag(r) and f(r,'wall_ms')<=250),
                wall_ms=round(f(r,'wall_ms'),5),xyz_cm=round(100*math.hypot(f(r,'xy_m'),f(r,'z_m')),5),angle_deg=round(f(r,'angle_deg'),5))
           for r in all_rows]
    write(out/'paired.csv',flags)
    print('score',len(flags),'calls',len(summary),'cells',len(adapt),'missing refinements')
if __name__=='__main__':main(*map(Path,sys.argv[1:5]),sys.argv[5:])
