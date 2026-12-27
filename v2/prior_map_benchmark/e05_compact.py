"""Persist scalar outcome witnesses and paired aggregate counts, no coordinate data."""
from pathlib import Path
import sys,csv,json,hashlib
from e05_score import S,csvrows
from prepare import read,digest
def w(p,rr):
    keys=list(dict.fromkeys(k for r in rr for k in r))
    with p.open('w') as f:
        d=csv.DictWriter(f,fieldnames=keys);d.writeheader();d.writerows([{k:json.dumps(v,separators=(',',':')) if isinstance(v,(dict,list,bool)) else v for k,v in r.items()} for r in rr])
def main(result,native,out,runs):
    x=read(result);assert x['native_calls']==3072
    meta=read(runs)
    for ds in S['datasets']:
        p=out/ds;p.mkdir(parents=True,exist_ok=True)
        for a in ['summary','pairwise','witnesses']:
            w(p/(a+'.csv'),[r for r in x[a] if r['dataset']==ds])
        (p/'receipts.json').write_text(json.dumps([r for r in x['receipts'] if r['dataset']==ds],indent=2)+'\n')
        masks=[]
        for m in S['modes']:
            rr=csvrows(native/ds/m/'bounded.csv')
            for c in dict.fromkeys(r['case'] for r in rr):
                a=sorted([r for r in rr if r['case']==c],key=lambda r:int(r['rank']))
                assert [int(r['rank']) for r in a]==list(range(32))
                cols=['quality','geometry','solver_good','coarse_attempt','coarse_ok','fine_attempt','strict','strict_correct','strict_danger',
                      'bounded_accept','bounded_correct','bounded_danger','kidnap_eligible']
                for b in S['budget_ms']:
                    cols += [f'{g}_{k}_{b}' for g in ('strict','bounded') for k in ('correct','danger')]
                d={k:''.join(r[k] if r[k] else 'x' for r in a) for k in cols}
                d.update({f'late_{b}':''.join(str(int(float(r['age_ms'])>b)) for r in a) for b in S['budget_ms']})
                masks.append(dict(dataset=ds,mode=m,case=c,**d))
        w(p/'masks.csv',masks)
        (p/'sha256.json').write_text(json.dumps({f.name:digest(f) for f in sorted(p.iterdir()) if f.is_file() and f.name!='sha256.json'},indent=2)+'\n')
    (out/'runs.json').write_text(json.dumps(meta,indent=2)+'\n')
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
