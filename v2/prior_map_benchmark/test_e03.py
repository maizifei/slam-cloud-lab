from e03_sweep import *
def test():
    ref=[1.,2.,3.,0.,0.,0.,1.]
    for i in range(24):
        for a,vs in AXES.items():
            for v in vs:
                s=seed(ref,a,v,i)
                xy,z,beta=accuracy(s,ref)
                expect=[v,0,0] if a=='xy_m' else [0,v,0] if a=='z_m' else [0,0,v]
                assert np.allclose([xy,abs(z),beta],expect,atol=1e-7)
    g=grid()
    assert len(g)==31 and len(set(z[0] for z in g))==31,len(g)
    rows=[dict(axis='zero',solver_good=1,xy_m=0,z_m=0,ns=str(i)) for i in range(24)]
    for _,a,v in g:
        if a in AXES:
            rows.extend(dict(axis=a,magnitude=json.dumps(v),solver_good=int(v<AXES[a][1]),xy_m=0,z_m=0,ns=str(i)) for i in range(24))
    b,c=bracket(rows)
    assert len(c)==16
    for a,v in AXES.items():
        assert b[a]['interval']==[v[0],(v[0]+v[1])/2,v[1]]
    print('E03 fixture: exact SE3 perturbations, balanced paired axes, midpoint selection PASS')
if __name__=='__main__':test()
