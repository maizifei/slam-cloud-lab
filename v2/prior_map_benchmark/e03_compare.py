"""Matched cascade vs fine comparisons and gate-ablation diagnostics."""
from pathlib import Path
from collections import defaultdict
from e03_score import rows,write,n,f,ag,ad,sg,pg,full_bad
import math,sys,numpy as np
def main(root,out,datasets):
    pair=[];quality=[]
    for ds in datasets:
        modes=('K1','K2','K3','K4','K5P','K5V')
        data={m:{(r['ns'],r['case']):r for r in rows(root/ds/m/'screen.csv') if r['case']!='e02'} for m in modes}
        allkeys=set(data['K1'])
        assert len(allkeys)==720 and all(set(v)==allkeys for v in data.values())
        def cohort(r):
            dist=math.hypot(f(r,'initial_xy_m'),f(r,'initial_z_m'))
            ang=f(r,'initial_angle_deg')
            if dist<=.5+1e-8 and ang<=5+1e-8:return 'near'
            if dist<=2+1e-8 and ang<=15+1e-8:return 'moderate'
            return 'outside'
        ids={k:cohort(v) for k,v in data['K1'].items()}
        for m in modes:
            dd=data[m]
            for k,r in dd.items():
                base=data['K1'][k]
                assert all(abs(f(r,t)-f(base,t))<1e-8 for t in ('initial_xy_m','initial_z_m','initial_angle_deg'))
                assert cohort(r)==ids[k]
        for group in ('all','near','moderate','outside'):
            ks=sorted(k for k in allkeys if group=='all' or ids[k]==group)
            for m in modes:
                a=[data[m][k] for k in ks]
                quality.append(dict(dataset=ds,cohort=group,mode=m,n=len(a),
                    solver_good=sum(sg(r) for r in a),actual_good=sum(ag(r) for r in a),actual_bad=sum(ad(r) for r in a),
                    no_prior_gate_good=sum(pg(r) for r in a),no_prior_gate_bad=sum(n(r,'quality')*n(r,'geometry')*full_bad(r) for r in a),
                    no_prior_gate_extra_good=sum(pg(r)*(1-n(r,'prior')) for r in a),
                    no_prior_gate_extra_bad=sum(n(r,'quality')*n(r,'geometry')*full_bad(r)*(1-n(r,'prior')) for r in a)))
            for base,other in [('K1','K5P'),('K3','K5V'),('K1','K2'),('K1','K3')]:
                a=[data[base][k] for k in ks];b=[data[other][k] for k in ks]
                pair.append(dict(dataset=ds,cohort=group,base=base,other=other,n=len(ks),
                    both_good=sum(ag(x)*ag(y) for x,y in zip(a,b)),
                    base_only_good=sum(ag(x)*(1-ag(y)) for x,y in zip(a,b)),
                    other_only_good=sum((1-ag(x))*ag(y) for x,y in zip(a,b)),
                    neither_good=sum((1-ag(x))*(1-ag(y)) for x,y in zip(a,b)),
                    base_danger=sum(ad(x) for x in a),other_danger=sum(ad(x) for x in b),
                    base_solver_good=sum(sg(x) for x in a),other_solver_good=sum(sg(x) for x in b)))
    write(out/'gate_ablation.csv',quality)
    write(out/'pair_delta.csv',pair)
if __name__=='__main__':main(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3:])
