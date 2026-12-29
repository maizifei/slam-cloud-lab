"""Cross-track comparison from independently scored E3-B2/B3 per-epoch data."""
import csv,json,sys,math
from pathlib import Path
from e06_b2d2c_audit import read,rows,sha,summarize
from e06_b2e3b_map import PROFILES
from e06_b2e3b_replay import STAGE,ROOT,LOCK_SHA,map_locks
METHODS=('S1','S4','S5')

def eq(a,b):
    if isinstance(a,dict):return a.keys()==b.keys() and all(eq(a[k],b[k]) for k in a)
    if isinstance(a,list):return len(a)==len(b) and all(eq(x,y) for x,y in zip(a,b))
    if isinstance(a,float):return b is not None and math.isclose(a,b,rel_tol=1e-9,abs_tol=1e-9)
    return a==b

def main(root,out):
    data={};support={};scores={};ep=None
    for method in METHODS:
        p=root/method;r=read(p/'result.json')
        assert r['dataset']=='D04' and r['method']==method and r['profiles']==list(PROFILES) and r['expected']==432
        assert not r['formal_accuracy'] and not r['promotion'] and not r['rank_allowed']
        if method=='S1':
            assert r['stage']=='E06-B2-E3-B2' and sha(p/'result.json')==sha(ROOT/'S1-result.json')
        else:assert r['stage']==STAGE and r['native_map_lock_sha256']==LOCK_SHA
        scores[method]=r;rr=rows(p/'per-epoch.csv');assert len(rr)==432*5
        data[method]={};support[method]={}
        for k in PROFILES:
            v=[x for x in rr if x['profile']==k];d={int(x['stamp_ns']):x for x in v};assert len(d)==len(v)==432
            ts=sorted(d)
            if ep is None:ep=ts
            else:assert ep==ts,'scored denominator changed'
            e={}
            for t,x in d.items():
                if x['class']=='missing':assert not x['xyz_m'];continue
                assert x['class'] in ('correct','danger','intermediate')
                p0={a:float(x[a]) for a in ('xyz_m','xy_m','z_m','angle_deg')}
                c='correct' if p0['xyz_m']<=.15 and p0['angle_deg']<=2 else ('danger' if p0['xyz_m']>.30 or p0['angle_deg']>5 else 'intermediate')
                assert c==x['class'];e[t]=dict(p0,**{'class':c})
            assert eq(summarize(e,ep),r['results'][k]['metrics']),(method,k)
            data[method][k]=e
            support[method][k]=[(d[t]['header_support_050'],d[t]['point_time_support_050']) for t in ep]
    assert all(scores[m]['coverage_receipt_sha256']==scores['S1']['coverage_receipt_sha256'] and scores[m]['coverage_csv_sha256']==scores['S1']['coverage_csv_sha256'] for m in METHODS)
    result={}
    for k in PROFILES:
        v=scores['S1']['results'][k]['map_variant']
        assert all(scores[m]['results'][k]['map_variant']==v and support[m][k]==support['S1'][k] for m in METHODS)
        common=sorted(set.intersection(*(set(data[m][k]) for m in METHODS)))
        allgood=sum(all(data[m][k].get(t,{}).get('class')=='correct' for m in METHODS) for t in ep)
        result[k]=dict(map_variant=v,expected=432,all_methods_matched=len(common),all_methods_correct=allgood,
            methods={m:dict(metrics=scores[m]['results'][k]['metrics'],initial_capture=scores[m]['results'][k]['initial_capture'],
            on_all_methods_common=summarize(data[m][k],common),full_common=scores[m]['full_common'].get(k),support_bins=scores[m]['results'][k]['support_bins'],
            diagnostics=scores[m]['results'][k]['diagnostics']) for m in METHODS})
    out.mkdir(parents=True,exist_ok=True)
    final=dict(stage=STAGE,expected=432,profiles=list(PROFILES),methods=list(METHODS),results=result,
        score_sha256={m:sha(root/m/'result.json') for m in METHODS},epoch_sha256={m:sha(root/m/'per-epoch.csv') for m in METHODS},
        qualification='D04 single-clip controlled sensitivity, S1 online frozen external LIO vs S4/S5 native offline internal prediction; diagnostic resource numbers are not directly comparable; no global ranking',
        formal_accuracy=False,promotion=False,rank_allowed=False)
    (out/'result.json').write_text(json.dumps(final,indent=2,allow_nan=False)+'\n')
    with (out/'paired-classes.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['profile','stamp_ns','header_support_050','point_time_support_050',*[m+'_class' for m in METHODS],*[m+'_xyz_m' for m in METHODS]])
        for k in PROFILES:
            for i,t in enumerate(ep):w.writerow([k,t,*support['S1'][k][i],*[data[m][k].get(t,{}).get('class','missing') for m in METHODS],*[data[m][k].get(t,{}).get('xyz_m','') for m in METHODS]])
    print({p:(r['all_methods_matched'],r['all_methods_correct']) for p,r in result.items()})

if __name__=='__main__':main(*map(Path,sys.argv[1:]))
