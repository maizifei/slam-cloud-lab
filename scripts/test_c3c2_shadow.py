"""Synthetic unit tests; no real replay claim."""
import numpy as np
from shadow_c3c2 import joint_fit,euler,evaluate
true=euler(.004,-.006,.2);t=np.array([0,0,.09])
rows=[]
for i in range(800):
    ts=i/10+1
    p=np.array([.13*ts,4*np.sin(ts*.2),.1*np.cos(ts*.2)])
    g=true@p+t
    rows.append(dict(timestamp=ts,process_t=ts+.001,lio_age=.05,pair_valid=1,normal_trusted=1,probe=0,reason='innovation_pass',
        **{'l'+k:float(v) for k,v in zip('xyz',p)},**{'g'+k:float(v) for k,v in zip('xyz',g)},**{'raw_s'+k:.06 for k in 'xyz'}))
ref=(euler(0,0,.2),np.zeros(3),0.)
for mode in (False,True):
    f=joint_fit(rows,ref,mode)
    assert f['rank']==3 and f['fit_z_rms_m']<1e-9
    assert np.max(np.abs(np.array(f['rpy_deg'])-np.degrees([.004,-.006,.2])))<1e-6
bad=[dict(x,ly=0.,lz=0.) for x in rows]
assert joint_fit(bad,ref,False) is None
al=[dict(timestamp=0,report_timestamp=0,qx=0,qy=0,qz=np.sin(.1),qw=np.cos(.1),tx=0,ty=0,tz=0)]
a=evaluate(rows,al,0,70,70)
assert len(a['decisions'])==1 and a['decisions'][0]['selected'] is not None
changed=[dict(x,gz=x['gz']+100) if x['timestamp']>70 else x for x in rows]
b=evaluate(changed,al,0,70,70)
assert a['decisions'][0]['selected']==b['decisions'][0]['selected']
assert a['decisions'][0]['candidates'][0]['validation']==b['decisions'][0]['candidates'][0]['validation']
assert a['decisions'][0]['candidates'][0]['test']!=b['decisions'][0]['candidates'][0]['test']
assert not evaluate([dict(x,process_t=1000) for x in rows],al,0,70,70)['decisions'][0]['candidates']
print('joint fit, rank deficiency, causal availability and future-test isolation passed')
