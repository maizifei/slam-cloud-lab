"""Recheck durable E04 evidence and gate consistency, using stdlib only."""
import csv,json,sys,hashlib
from pathlib import Path
BASE=Path(__file__).resolve().parent
ROOT=BASE/'evidence/e04'
DS=('D01','D03','D04');MODES=('K0','K1','K2','K3','K4')
def read(p):return json.loads(p.read_text())
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify():
    plan=read(BASE/'e04-request.json');pol=read(BASE/'e04-integrity.json');r=read(BASE/'e04-run.json')
    assert r['integrity_sha256']==digest(BASE/'e04-integrity.json') and not r['promotion']
    run=read(ROOT/'runs.json');assert len(run['native'])==15
    counts={k:0 for k in ['native_calls','static_events','temporal_episodes','zero_witnesses','cold_unsafe','tracking_unsafe']}
    for ds in DS:
        d=ROOT/ds
        h=read(d/'sha256.json');assert set(h)=={p.name for p in d.iterdir() if p.is_file() and p.name!='sha256.json'}
        for n,v in h.items():assert digest(d/n)==v
        m=read(d/'manifest.json');assert digest(d/'manifest.json')==r['manifest_sha256'][ds]
        assert m['plan_sha256']==digest(BASE/'e04-request.json') and m['dataset']==ds and len(m['ns'])==len(set(m['ns']))==32
        assert m['no_overlap_seed_clearance_m']>=25 and m['native_cases']==[x['id'] for x in plan['cases']]
        assert all(v['added']==(v['original']+3)//4 for v in m['dynamic_scans'].values())
        receipts=read(d/'receipts.json');assert {a['mode'] for a in receipts}==set(MODES) and len(receipts)==5
        for a in receipts:
            assert a['complete'] and not a['promotion'] and a['dataset']==ds and a['binary_sha256']==plan['binary_sha256']
            assert a['manifest_sha256']==r['manifest_sha256'][ds] and a['integrity_sha256']==r['integrity_sha256']
            assert a['fixture_lock_sha256']==m['fixture_lock_sha256']
            assert a['rows']==sum(x['rows'] for x in a['runs'])==288
            counts['native_calls']+=a['rows']
        arts=read(d/'artifacts.json');assert len(arts)==5 and arts==[a for a in run['native'] if a['dataset']==ds]
        n=rows(d/'native_summary.csv');assert len(n)==45 and {(x['mode'],x['case']) for x in n}=={(a,b) for a in MODES for b in m['native_cases']}
        for x in n:
            assert int(x['n'])==32 and int(float(x['geometry_accept']))==int(x['emitted'])
            for k in ('wall_ms','cpu_ms'):
                a,b,c=json.loads(x[k]);assert 0<=a<=b<=c
        static={};temporal={}
        for typ,key,nexpect,expected in [
          ('events',('mode','event','policy'),380,{(a,e[0],p) for a in MODES for e in pol['events'] for p in pol['policies']}),
          ('episodes',('mode','pattern','block','policy'),260,{(a,e[0],str(b),p) for a in MODES for e in pol['temporal']['patterns'] for b in range(2) for p in ('G3_multihypothesis','G4_temporal')})]:
            keyfn=lambda x:tuple(x[k] for k in key)
            zz=rows(d/(typ+'.csv'));mm=rows(d/(typ+'_masks.csv'));idx={keyfn(x):x for x in mm}
            assert len(zz)==len(mm)==len(idx)==nexpect and {keyfn(x) for x in zz}==expected==set(idx)
            for x in zz:
                q=idx[keyfn(x)];size=int(x['n']);assert size==(32 if typ=='events' else 16)
                ks=('emitted','invalid','large','ambiguity','unsafe','correct','unscored')
                assert all(len(q[k])==size and set(q[k])<=set('01') and q[k].count('1')==int(x[k]) for k in ks)
                for a,b,c,e,u,v,w in zip(*(q[k] for k in ks)):
                    assert int(u)==int('1' in (b,c,e)) and all(y=='0' or a=='1' for y in (b,c,e,v,w)) and not(v=='1' and (u=='1' or w=='1'))
                rc=json.loads(x['reason_counts'] if typ=='events' else x['reasons']);assert sum(rc.values())==size
                if typ=='events':
                    static[keyfn(x)]=x;counts['static_events']+=size
                    if x['policy']!='G0_geometry' and x['event'] in ('wrong_version','wrong_frame','wrong_tile','shifted_hash','floor_known','repeat_known'):assert int(x['emitted'])==0
                    if x['policy'] in ('G2_fresh','G3_multihypothesis') and x['event'] in ('stale400','stale2200'):assert int(x['emitted'])==0
                    if x['event']=='missing':assert int(x['emitted'])==0
                else:
                    temporal[keyfn(x)]=x;counts['temporal_episodes']+=1
                    start,end=int(x['fault_start']),int(x['fault_end'])
                    assert q['unsafe'][start:end].count('1')==int(x['fault_unsafe'])
                    assert int(x['wrong_episode'])==int('1' in q['unsafe'])
                    assert int(x['longest_unsafe_epochs'])==max(map(len,q['unsafe'].split('0')))
                    ep=json.loads(x['epoch_time_s']);assert len(ep)==16 and all(a<b for a,b in zip(ep,ep[1:]))
                    if x['policy']=='G4_temporal':
                        assert q['emitted'][:2]=='00'
                        if x['pattern'] in ('floor_cold','repeat_cold'):counts['cold_unsafe']+=int(x['fault_unsafe'])
                        if x['pattern'] in ('floor_tracking','repeat_tracking','bias_tracking'):counts['tracking_unsafe']+=int(x['fault_unsafe'])
        for a in MODES:
            for e in pol['events']:
                z=[int(static[a,e[0],p]['emitted']) for p in pol['policies']];assert z==sorted(z,reverse=True)
        w=rows(d/'witnesses.csv');assert len(w)==(5 if ds=='D01' else 4)
        for a in w:
            assert int(a['rows'])==32 and int(a['accepted_mismatches'])==0 and max(float(a['max_xyz_delta_m']),float(a['max_angle_delta_deg']))<1e-5
            counts['zero_witnesses']+=32
    assert counts['native_calls']==4320 and counts['static_events']==36480 and counts['temporal_episodes']==780 and counts['zero_witnesses']==416
    print('E04 evidence verified',json.dumps(counts,sort_keys=True))
if __name__=='__main__':verify()
