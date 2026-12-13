"""Numerical self-test for C1 retrospective diagnostic, no real replay results."""
import sys, pathlib, ast, numpy as np
p=pathlib.Path(__file__).with_name('compare_run11c3c1.py')
# Extract definitions only; comparator has a command-line main body.
tree=ast.parse(p.read_text())
nodes=[n for n in tree.body if isinstance(n,(ast.Import,ast.ImportFrom,ast.FunctionDef))]
env={};sys.path.insert(0,str(p.parent))
exec(compile(ast.Module(body=nodes,type_ignores=[]),str(p),'exec'),env)
f=env['fit_window'];exp=env['exp3']
R=exp(np.array([.004,-.006,.003])); t=np.array([.12,-.07,.09])
rows=[]
for i in range(80):
    x=np.array([i*.3,3*np.sin(i*.12),.04*np.cos(i*.1)])
    g=R@x+t
    rows.append(dict(timestamp=i,process_t=i+.01,lio_age=.05,pair_valid=1,normal_trusted=1,reason='innovation_pass',
       **{'l'+k:float(v) for k,v in zip('xyz',x)},**{'g'+k:float(v) for k,v in zip('xyz',g)},**{'raw_s'+k:.06 for k in 'xyz'}))
a=[dict(report_timestamp=79.5,qx=0,qy=0,qz=0,qw=1,tx=0,ty=0,tz=0)]
r=f(rows,a,80,80)
assert r['n']==80 and r['rank']==6 and r['fit_3d_rms_m']<1e-8 and np.linalg.norm(np.array(r['fitted_t_m'])-t)<1e-8
# Cannot use a future report or future pair.
assert not f(rows,[dict(a[0],report_timestamp=81)],80,80)['available']
rows[-1]['process_t']=80.1
assert f(rows,a,80,80)['n']==79
for x in rows:x['ly']=x['lz']=0.
r=f(rows,a,80,80)
assert r['rank']<6 and r['formal_cov_proxy'] is None
print('C1 diagnostic geometry, rank deficiency and causal cutoff tests passed')
