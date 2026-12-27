"""Standalone standard-library verification of durable E03 evidence."""
import csv,json,sys,hashlib,math
from pathlib import Path
from collections import defaultdict
ROOT=Path(__file__).resolve().parent/'evidence/e03'
MODES=('K1','K2','K3','K4','K5P','K5V')
AXES=('xy_m','yaw_deg','z_m','roll_deg','pitch_deg')
def read(p):return json.loads(p.read_text())
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def key(x):return x['mode'],x['phase'],x['case']
def i(x,n):return int(x[n])
def verify(ds):
    d=ROOT/ds;request=read(ROOT.parent.parent/'e03-request.json')
    sums=read(d/'sha256.json')
    assert set(sums)=={p.name for p in d.iterdir() if p.is_file() and p.name!='sha256.json'}
    for n,h in sums.items():assert hashlib.sha256((d/n).read_bytes()).hexdigest()==h
    cells=csvrows(d/'cells.csv');masks=csvrows(d/'masks.csv');idx={key(x):x for x in masks}
    assert len(cells)==len(idx)==len(masks)
    table={key(x):x for x in cells}
    assert set(table)==set(idx)
    assert all(x['dataset']==ds for x in cells+masks)
    frames={r['phase']:r['ns'] for r in read(d/'frame_index.json')}
    assert len(set(frames['screen']))==len(frames['screen'])==24
    assert len(set(frames['reserve']))==len(frames['reserve'])==8
    assert not set(frames['screen'])&set(frames['reserve'])
    for k,x in table.items():
        r=idx[k];a=r['accepted'];s=r['solver_good'];q=r['quality_good'];p=r['prior'];t=r['timely_correct'];g=r['flags']
        assert len(a)==len(s)==len(q)==len(p)==len(t)==len(g)==i(x,'n')==len(frames[k[1]])
        assert set(g)<=set('ADGSR') and all(set(z)<=set('01') for z in (a,s,q,p,t))
        assert a.count('1')==i(x,'accepted')
        assert s.count('1')==i(x,'solver_good_3d')
        assert q.count('1')==i(x,'geometry_good_3d')
        assert g.count('A')==i(x,'accepted_3d') and g.count('D')==i(x,'danger_3d') and g.count('G')==i(x,'prior_rejected_good_3d')
        assert t.count('1')==i(x,'correct_250ms')
        assert all(z!='1' or y=='A' for z,y in zip(t,g))
        assert all(y not in 'AD' or z=='1' for z,y in zip(a,g))
        z=idx[k[0],k[1],'zero']['solver_good']
        assert z.count('1')==i(x,'zero_solver_good')
        assert sum(b==c=='1' for b,c in zip(s,z))==i(x,'retained_solver_good_3d')
    modes=csvrows(d/'overall.csv')
    assert {x['mode'] for x in modes}==set(MODES) and len(modes)==6
    for r in modes:
        a=[x for x in cells if x['mode']==r['mode'] and x['phase']=='screen' and x['case']!='e02']
        assert len(a)==30 and sum(i(x,'n') for x in a)==i(r,'n')==720
        for aa,bb in [('accepted','accepted'),('accepted_3d','correct_xyz'),('danger_3d','danger_xyz'),('solver_good_3d','solver_good_xyz'),('prior_rejected_good_3d','prior_only_good_xyz'),('correct_250ms','correct_xyz_under250ms'),('timeout_250ms','over250ms')]:
            assert sum(i(x,aa) for x in a)==i(r,bb),(ds,r['mode'],aa)
        assert i(r,'correct_xyz_under250ms')+i(r,'correct_xyz_over250ms')==i(r,'correct_xyz')
        assert i(r,'reserve_calls')==sum(i(x,'n') for x in cells if x['mode']==r['mode'] and x['phase']=='reserve')
        assert float(r['wall_p50_ms'])<=float(r['wall_p95_ms'])<=float(r['wall_p99_ms'])
    b=read(d/'boundaries.json')
    assert len(b)==30
    for x in b:
        assert x['axis'] in AXES and not x['unresolved_reserve']
        m=x['mode'];zero=i(table[m,'screen','zero'],'solver_good_3d')
        assert zero==x['screen_zero_solver_good']
        contiguous=True;absolute=None;prev=0;interval=None
        for v,rate,good,danger in x['screen_rates']:
            name='zero' if v==0 else x['axis']+'_'+format(v,'.8g').replace('.','p')
            c=table[m,'screen',name]
            assert good==i(c,'accepted_3d') and danger==i(c,'danger_3d')
            if zero:assert math.isclose(rate,i(c,'retained_solver_good_3d')/zero)
            else:assert rate is None
            if contiguous and good>=20 and danger==0:absolute=v
            else:contiguous=False
            if v and zero>=4 and interval is None and rate<.8:interval=[prev,(prev+v)/2,v]
            prev=v
        assert x['absolute_safe_tested_prefix']==absolute and x['conditional_raw_bracket']==interval
        if interval:assert [r['level'] for r in x['reserve']]==interval
    assert read(d/'refinement_needed.json')==[]
    witnesses=csvrows(d/'witness.csv')
    assert {r['mode'] for r in witnesses}==set(MODES[:4]) and all(int(r['matched'])==24 and max(float(r[k]) for k in ('max_xy_m','max_z_m','max_angle_deg'))<1e-5 for r in witnesses)
    gates=csvrows(d/'gate_ablation.csv');pairs=csvrows(d/'pair_delta.csv')
    assert len(gates)==24 and len(pairs)==16
    gg={(x['cohort'],x['mode']):x for x in gates}
    for m in MODES:
        a=gg['all',m]
        assert i(a,'n')==720
        for k in ('n','solver_good','actual_good','actual_bad','no_prior_gate_good','no_prior_gate_bad','no_prior_gate_extra_good','no_prior_gate_extra_bad'):
            assert sum(i(gg[g,m],k) for g in ('near','moderate','outside'))==i(a,k)
        assert i(a,'no_prior_gate_good')==i(a,'actual_good')+i(a,'no_prior_gate_extra_good')
        assert i(a,'no_prior_gate_bad')==i(a,'actual_bad')+i(a,'no_prior_gate_extra_bad')
        r=next(x for x in modes if x['mode']==m)
        assert i(a,'actual_good')==i(r,'correct_xyz') and i(a,'actual_bad')==i(r,'danger_xyz')
    for x in pairs:
        a=gg[x['cohort'],x['base']];b=gg[x['cohort'],x['other']]
        assert i(x,'n')==i(a,'n')==i(b,'n')==sum(i(x,k) for k in ('both_good','base_only_good','other_only_good','neither_good'))
        assert i(a,'actual_good')==i(x,'both_good')+i(x,'base_only_good')
        assert i(b,'actual_good')==i(x,'both_good')+i(x,'other_only_good')
        assert i(a,'actual_bad')==i(x,'base_danger') and i(b,'actual_bad')==i(x,'other_danger')
    receipts=read(d/'receipts.json')
    assert len(receipts)==6 and len({r['binary_sha256'] for r in receipts})==1 and len({r['fixture_lock_sha256'] for r in receipts})==1
    for r in receipts:
        assert r['dataset']==ds and r['complete'] and r['promotion'] is False and r['formal_accuracy'] is False
        assert r['screen']['rows']==744
        assert r['reserve']['rows']==sum(i(x,'n') for x in cells if x['mode']==r['mode'] and x['phase']=='reserve')
    calls=sum(i(x,'n') for x in cells)
    print(ds,calls,'calls,',len(cells),'cells, exact witness, masks and complete adaptive brackets PASS')
    return calls
if __name__=='__main__':
    ds=sys.argv[1:] or ['D03','D04']
    print('E03 verified',sum(verify(d) for d in ds),'calls')
