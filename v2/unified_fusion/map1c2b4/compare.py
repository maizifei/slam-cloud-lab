"""Verify independent CI reproduction against local archival evaluation."""
import json,math,sys
def compare(a,b,path=''):
    if isinstance(a,bool) or a is None or isinstance(a,(str,int)):
        assert a==b,(path,a,b)
    elif isinstance(a,float):
        assert isinstance(b,(float,int)) and math.isclose(a,b,rel_tol=0,abs_tol=1e-6),(path,a,b)
    elif isinstance(a,list):
        assert len(a)==len(b),path
        for i,(x,y) in enumerate(zip(a,b)):compare(x,y,path+'/'+str(i))
    elif isinstance(a,dict):
        assert a.keys()==b.keys(),path
        for k in a:compare(a[k],b[k],path+'/'+k)
    else:raise TypeError(type(a))
if __name__=='__main__':
    with open(sys.argv[1]) as f:a=json.load(f)
    with open(sys.argv[2]) as f:b=json.load(f)
    compare(a,b)
    print('Independent offline checkpoint evaluation reproduces local report.')
