"""Check immutable trace identity, exact categorical counts and numerical replay tolerance."""
import json, math, sys
from pathlib import Path
def compare(a,b,path):
    if isinstance(a,dict):
        assert set(a)<=set(b),path
        for k,v in a.items():compare(v,b[k],path+'.'+k)
    elif isinstance(a,list):
        assert len(a)==len(b),path
        for i,(x,y) in enumerate(zip(a,b)):compare(x,y,f'{path}[{i}]')
    elif isinstance(a,float):
        assert math.isclose(a,b,rel_tol=1e-8,abs_tol=1e-8),(path,a,b)
    else:
        assert a==b,(path,a,b)
a=json.loads(Path(sys.argv[1]).read_text())
b=json.loads(Path(sys.argv[2]).read_text())[a['dataset']]
summary=dict(a)
summary['pairwise']={k:{'common':v['common'],'a_rmse_m':v['a']['rmse_m'],'b_rmse_m':v['b']['rmse_m']} for k,v in a['pairwise'].items()}
compare(b,summary,a['dataset'])
assert not a['formal_accuracy'] and not a['rank_allowed'] and not a['promotion']
print('Exact trace identity, counts and numerical reproduction PASS:',a['dataset'])
