import json,math,sys
from pathlib import Path
IDS=('B00','B10','B01','B11')
def parse(path):
    seen={}
    for line in path.read_text().splitlines():
        if 'HF_E2BR_ASSOC,' not in line:continue
        fields=line.split('HF_E2BR_ASSOC,',1)[1].split(',')
        if len(fields)!=6:raise ValueError(fields)
        factor,t,key,dt,g,ok=fields
        assert factor in ('LioAbsolute','GNSS_fixed')
        t,key,dt,g=map(float,(t,key,dt,g));ok=int(ok)
        assert math.isfinite(t) and g==.025 and ok in (0,1)
        d=seen.setdefault(factor,dict(attempts=0,accepted=0,rejected=0,above_20ms=0,max_abs_dt_ms=0.0))
        d['attempts']+=1
        if ok:
            assert math.isfinite(key) and math.isfinite(dt) and abs(dt)<=.025000001
            assert abs((key-t)-dt)<1e-6
            d['accepted']+=1
            d['above_20ms']+=int(abs(dt)>.020)
            d['max_abs_dt_ms']=max(d['max_abs_dt_ms'],abs(dt)*1000)
        else:d['rejected']+=1
    return seen
def validate(root, base):
    out={}
    for v in IDS:
        d=parse(root/v/'hf.log'); counts=base['variants'][v]['counts']
        ok=set(d)=={'LioAbsolute','GNSS_fixed'} and all(
          k in counts and n['attempts']==counts[k]['buffered']+counts[k]['buffer_rejected']+counts[k]['association_rejected']
          and n['accepted']==counts[k]['buffered']+counts[k]['buffer_rejected']
          and n['rejected']==counts[k]['association_rejected']
          and n['rejected']==0 for k,n in d.items())
        out[v]=dict(counts=d,gate_proven=ok)
    return dict(variants=out,all_pass=all(v['gate_proven'] for v in out.values()))
if __name__=='__main__':
    root,base,out=map(Path,sys.argv[1:])
    d=validate(root,json.loads(base.read_text()))
    out.write_text(json.dumps(d,indent=2));print(json.dumps(d,indent=2));assert d['all_pass'],'fixed gate not verified'
