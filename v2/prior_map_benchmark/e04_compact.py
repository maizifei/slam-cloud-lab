"""Compact E04 evidence without map or trajectory coordinates; retain all outcome masks."""
from pathlib import Path
import csv,json,sys,hashlib
def read(p):return json.loads(p.read_text())
def jd(d):return json.dumps(d,separators=(',',':'),sort_keys=True)
def write(p,rows):
    rows=[{k:jd(v) if isinstance(v,(dict,list,bool)) else v for k,v in r.items()} for r in rows]
    with p.open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def compact(src,frozen,out,artifacts):
    a=read(artifacts);d=read(src);assert d['native_calls']==4320
    for ds in ('D01','D03','D04'):
        dest=out/ds;dest.mkdir(exist_ok=True,parents=True)
        for typ in ('native_summary','events','episodes','witnesses'):
            r=[r for r in d[typ] if r['dataset']==ds]
            if typ in ('events','episodes'):
                keys=('dataset','mode','event','policy') if typ=='events' else ('dataset','mode','pattern','block','policy')
                write(dest/(typ+'_masks.csv'),[{**{k:v[k] for k in keys},**v['masks']} for v in r])
                for v in r:v.pop('masks')
            write(dest/(typ+'.csv'),r)
        man=read(frozen/ds/'manifest.json')
        (dest/'manifest.json').write_bytes((frozen/ds/'manifest.json').read_bytes())
        receipt=[r for r in d['receipts'] if r['dataset']==ds]
        (dest/'receipts.json').write_text(json.dumps(receipt,indent=2)+'\n')
        (dest/'artifacts.json').write_text(json.dumps([x for x in a['native'] if x['dataset']==ds],indent=2)+'\n')
        (dest/'sha256.json').write_text(json.dumps({p.name:sha(p) for p in sorted(dest.iterdir()) if p.is_file() and p.name!='sha256.json'},indent=2)+'\n')
    (out/'runs.json').write_text(json.dumps(a,indent=2)+'\n')
if __name__=='__main__':compact(*map(Path,sys.argv[1:]))
