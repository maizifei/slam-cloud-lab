"""Verify the retained benchmark evidence with Python 3 and the standard library only."""
import math,csv,hashlib,json,statistics
from pathlib import Path
D=Path(__file__).parent/'evidence'
def rows(name):
    with (D/name).open() as f:return list(csv.DictReader(f))
def read(name):return json.loads((D/name).read_text())
def eq(x,y):assert math.isclose(x,y,abs_tol=1e-8,rel_tol=1e-9),(x,y)
def rms(a):return math.sqrt(statistics.mean(v*v for v in a))
def check():
    assert __debug__,'Run without -O'
    hashes=read('checksums.json')
    assert set(hashes)=={p.name for p in D.iterdir() if p.is_file() and p.name!='checksums.json'}
    for f,h in hashes.items():assert hashlib.sha256((D/f).read_bytes()).hexdigest()==h,f
    data=read('summary.json')
    assert data['same_algorithm_outputs_identical'] and data['repetitions']==3
    assert data['promotion'] is data['online_hf'] is False
    c=rows('controls.csv');s=rows('stress.csv');r=rows('resources.csv');arrival=rows('arrival_controls.csv')
    a=read('arrival.json')
    flags=rows('nominal_flags.csv')
    assert len(flags)==len(set(x['ns'] for x in flags))==566
    common=set.intersection(*[{x['point'] for x in c if int(x['accepted']) and x['mode']==m} for m in data['results']])
    assert sorted(common)==data['common'] and len(common)==14
    for mode,v in data['results'].items():
        def select(Z):return [x for x in Z if x['mode']==mode]
        C,S,R,H=map(select,[c,s,r,arrival])
        assert len(C)==len(set(i['point'] for i in C))==16
        assert len(S)==len(set((i['point'],i['case']) for i in S))==128
        assert len(R)==3 and len(H)==48
        assert all(int(i['different_non_time_rows'])==0 for i in R)
        assert sum(x[mode]=='G' for x in flags)==v['accepted']
        for name in ['cpu_ms','rss_mib','wall_p50','wall_p95','wall_p99','max_gap_s','setup_ms']:
            eq(statistics.median(float(x[name]) for x in R),v[name])
        for x in S:
            assert int(x['good'])==(int(x['accepted']) and float(x['xy_cm'])<=15)
            assert int(x['bad'])==(int(x['accepted']) and float(x['xy_cm'])>30)
        for k,total in v['stress'].items():assert sum(int(x[k]) for x in S)==total
        eq(rms([float(x['raw_xy_cm']) for x in C]),v['raw_xy_cm'])
        eq(rms([float(x['raw_xy_cm']) for x in C if x['point'] in common]),v['common_xy_cm'])
        eq(rms([float(x['propagated_xy_cm']) for x in C]),v['bridge_xy_cm'])
        for trial in a['modes'][mode]:
            h=[x for x in H if int(x['rep'])==trial['rep']]
            assert len(h)==16 and all(int(x['used_source_ns'])<int(x['modeled_delivery_ns']) for x in h)
            eq(rms([float(x['lio_xy_cm']) for x in h]),a['initial_gnss_then_local_lio']['all']['xy_rmse_cm'])
            eq(rms([float(x['available_xy_cm']) for x in h]),trial['metrics']['all']['xy_rmse_cm'])
            assert sum(float(x['available_xy_cm'])<float(x['lio_xy_cm']) for x in h)==trial['better_xy']
        print(mode,'D01 OK')
    mask=rows('jeplo_flags.csv');j=rows('jeplo.csv')
    assert len(mask)==len(set(x['ns'] for x in mask))==207
    for x in j:
        k=x['trial']+'_'+x['mode']
        assert all(i[k] in ('G','A','D','R') for i in mask)
        for label,code in [('correct','G'),('danger','D'),('accepted','GAD')]:
            assert sum(i[k] in code for i in mask)==int(x[label])
        if x['trial'] in ['repeat','leaf20']:assert all(i[k]==i['combined_'+x['mode']] for i in mask)
    print('D03',len(j),'cases x 207 queries OK')
    got=rows('cohorts.csv')
    marks=rows('latency.csv')
    assert len(got)==21 and len(marks)==126
    for row in got:
        assert int(row['n'])=={'all':16,'outage':13,'regression':4}[row['cohort']]
    for m in data['results']:
        for rep in range(1,4):
            tests=[x for x in marks if x['mode']==m and int(x['rep'])==rep]
            assert [int(x['post_match_delay_ms']) for x in tests]==[0,50,100,200,250,400,2200]
            counts=[int(x['fresh_geometry_accepted']) for x in tests]
            assert counts==sorted(counts,reverse=True) and counts[-1]==0
            assert all(int(x['expired'])+int(x['fresh_geometry_accepted'])==data['results'][m]['accepted'] for x in tests)
    witness=read('seed_witness.json')
    assert witness['checks']==4164 and witness['max_abs_shift_difference_m']<1.e-8 and witness['max_abs_angle_difference_deg']<1.e-7
    tally=json.loads((D.parent/'protocol.json').read_text())
    assert [len(tally[k]) for k in ('algorithms','datasets','experiments')]==[28,23,16]
    assert all(len(tally[k])==len(set(row['id'] for row in tally[k])) for k in ('algorithms','datasets','experiments'))
    assert read('runs.json')['promotion'] is False
    hard=read('koide.json')
    assert hard['complete'] and hard['audit_complete'] and hard['online'] is hard['promotion'] is False
    assert hard['points_to_reference']['n']==hard['points_to_custom']['n']==5147
    assert hard['custom_to_reference']['n']==5225
    table=rows('koide.csv');features=rows('koide_flags.csv')
    assert len(features)==len(set(x['ns'] for x in features))==hard['query']['used']
    assert len(table)==6 and {x['mode'] for x in table}==set(data['results'])
    times=rows('koide_ms.csv')
    assert [x['ns'] for x in features]==[x['ns'] for x in times]
    for row in table:
        m=row['mode']
        assert sum(float(x[m])>250 for x in times)==int(row['over_250_ms'])
        assert sum(float(x[m])<=250 and y[m]=='G' for x,y in zip(times,features))==int(row['good_le250_ms'])
        assert sum(float(x[m])>1000 and y[m]=='R' for x,y in zip(times,features))==int(row['rejected_over_1000ms'])
        assert all(i[m] in ('G','A','D','R') for i in features)
        for label,code in [('correct','G'),('danger','D'),('accepted','GAD')]:
            assert sum(i[m] in code for i in features)==int(row[label])==hard['methods'][m][label]
    assert len(read('runs.json')['runs'])==7
    print('D04',len(features),'queries x 6 methods OK')
    print('Verified',len(hashes),'evidence files')
if __name__=='__main__':check()
