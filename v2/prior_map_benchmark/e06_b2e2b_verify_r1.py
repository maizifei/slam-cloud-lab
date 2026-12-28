"""Verify independent repeat of corrected score against the control-side result."""
import json,math,sys
from pathlib import Path

def compare(a,b,p='$'):
    if isinstance(a,dict):
        assert isinstance(b,dict) and a.keys()==b.keys(),p
        for k in a:compare(a[k],b[k],p+'.'+k)
    elif isinstance(a,list):
        assert isinstance(b,list) and len(a)==len(b),p
        for i,(x,y) in enumerate(zip(a,b)):compare(x,y,p+f'[{i}]')
    elif isinstance(a,float):
        assert isinstance(b,(float,int)) and math.isclose(a,b,abs_tol=1e-9,rel_tol=1e-9),(p,a,b)
    else:assert type(a)==type(b) and a==b,(p,a,b)

if __name__=='__main__':
    method=sys.argv[1];assert method in ('S1','S4','S5')
    expected=Path(__file__).parent/'evidence/e06/B2-E2-B'/f'{method}-corrected.json'
    compare(json.loads(expected.read_text()),json.loads(Path(sys.argv[2]).read_text()))
    print(method,'R1 corrected result matches independent control-side calculation')
