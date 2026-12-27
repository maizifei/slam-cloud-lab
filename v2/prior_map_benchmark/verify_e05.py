"""Verify durable E05 A1 scalar and mask evidence independent of original binary."""
from pathlib import Path
import sys,csv,json,hashlib
BASE=Path(__file__).resolve().parent;S=json.loads((BASE/'e05-request.json').read_text())
ROOT=BASE/'evidence/e05'
def read(p):return json.loads(p.read_text())
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def select(ms,mode,group,split):
    a={}
    for k,m in ms.items():
        if k[0]!=mode:continue
        c=k[1]
        if not (c.startswith(group) if group!='wrong_anchor_eligible' else c=='wrong_anchor'):continue
        for i in range(32):
            if split=='screen' and i%4==3 or split=='reserve' and i%4!=3:continue
            if group=='wrong_anchor_eligible' and m['kidnap_eligible'][i]!='1':continue
            a[c,i]={k:v[i] for k,v in m.items() if k not in ('dataset','mode','case')}
    return a
def count(a,key):return sum(x[key]=='1' for x in a.values())
def verify():
    runs=read(ROOT/'runs.json');assert len(runs['native'])==12
    total=0;w=0
    for ds in S['datasets']:
        d=ROOT/ds
        hashes=read(d/'sha256.json')
        assert set(hashes)=={x.name for x in d.iterdir() if x.is_file() and x.name!='sha256.json'}
        for name,h in hashes.items():assert digest(d/name)==h
        rec=read(d/'receipts.json');assert len(rec)==6 and {x['mode'] for x in rec}==set(S['modes'])
        for r in rec:
            assert r['rows']==256 and r['binary_sha256']==S['binary_sha256'] and r['request_sha256']==digest(BASE/'e05-request.json')
            assert r['fixture_sha256']==S['locks'][ds]['fixture'] and r['reference_sha256']==S['locks'][ds]['reference']
            assert r['complete'] and not r['promotion'];total+=r['rows']
        ms={(r['mode'],r['case']):r for r in rows(d/'masks.csv')}
        assert len(ms)==48 and set(ms)=={(m,c) for m in S['modes'] for c in ('zero','L1_0','L1_1','L2_0','L2_1','L3_0','L3_1','wrong_anchor')}
        for (m,c),r in ms.items():
            for k,v in r.items():
                if k in ('mode','case','dataset'):continue
                assert len(v)==32 and set(v)<={'0','1','x'}
                if k.startswith('bounded'):assert ('x'in v)==(c=='wrong_anchor')
        for r in rows(d/'summary.csv'):
            a=select(ms,r['mode'],r['group'],r['split']);assert len(a)==int(r['n'])
            for k in next(iter(ms.values())):
                if k in r and r[k]!='' and k not in ('mode','case','dataset'):assert int(r[k])==count(a,k),(ds,r['mode'],r['group'],k)
        for r in rows(d/'pairwise.csv'):
            a=select(ms,r['base'],r['group'],r['split']);b=select(ms,r['other'],r['group'],r['split'])
            assert set(a)==set(b) and len(a)==int(r['n'])
            suff='_'+r['budget_ms'] if r['budget_ms'] else ''
            good=r['gate']+'_correct'+suff;bad=r['gate']+'_danger'+suff
            p=[(a[k][good],b[k][good]) for k in a]
            for k,v in [('both',('1','1')),('base_only',('1','0')),('other_only',('0','1')),('neither',('0','0'))]:
                assert int(r[k])==p.count(v)
            assert int(r['base_danger'])==count(a,bad) and int(r['other_danger'])==count(b,bad)
        for r in rows(d/'witnesses.csv'):
            assert int(r['rows'])==32 and max(float(r['max_xyz_delta_m']),float(r['max_angle_delta_deg']))<1e-5;w+=32
    assert total==3072 and w==384
    print('E05 A1 durable evidence verified: 3072 native calls, 384 zero witnesses')
if __name__=='__main__':verify()
