"""Permit small floating-point library variation, not changed input or claims."""
import json,math,sys
a,b=[json.load(open(p)) for p in sys.argv[1:]]
def check(a,b):
    if type(a) is float:
        assert isinstance(b,(int,float)) and math.isclose(a,b,abs_tol=1e-6,rel_tol=1e-8),(a,b)
    elif type(a) is dict:
        assert a.keys()==b.keys()
        for k in a:check(a[k],b[k])
    elif type(a) is list:
        assert len(a)==len(b)
        for x,y in zip(a,b):check(x,y)
    else:assert a==b,(a,b)
check(a,b)
