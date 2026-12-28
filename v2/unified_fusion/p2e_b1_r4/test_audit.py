#!/usr/bin/env python3
from collections import Counter
from copy import deepcopy
from audit import close
def row(event,t,state,w,p):return dict(event=event,observation_t=t,state_t=state,witness_t=w,pending=p)
t0=100.098;t1=100.198
rows=[row('enqueue',t0,100.,-1.,1),row('enqueue',t1,100.,-1.,2),
      row('release',t0,100.1,100.1,1),row('release',t1,100.2,100.2,0)]
raw=Counter({t0:1,t1:1})
assert close(rows,raw)['released']==2
assert close([],raw)['released']==0
bad=[rows[:-1],rows[:2]+[rows[3],rows[2]]]
for k,v in [('state_t',100.),('witness_t',100.05),('pending',0)]:
    a=deepcopy(rows);a[2][k]=v;bad.append(a)
for a in bad:
    try:close(a,raw)
    except AssertionError:pass
    else:raise AssertionError('accepted bad tape')
for r in (Counter({t0:0,t1:1}),Counter({t0:2,t1:1})):
    try:close(rows,r)
    except AssertionError:pass
    else:raise AssertionError('accepted bad factor tape')
print('positive, empty, seven negative lifecycle audits PASS')
