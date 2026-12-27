#!/usr/bin/env python3
from audit import check_trace
def row(event,epoch,oldest=-1,lo=-1,hi=-1):
    return dict(event=event,epoch=epoch,oldest=oldest,lo=lo,hi=hi)
t0=100.006
events=[row('admitted',100.),row('first_history',t0,t0,t0,t0),row('no_bracket',100.,t0,-1,t0),row('admitted',101.),row('matched',101.,100.0,100.98,101.005)]
s=dict(gnss_admitted=2,gnss_matched=1,gnss_seen=3,gnss_rejected=0,gnss_waiting=1,gnss_nonmonotonic=0,gnss_queue_drop=0,gnss_pending_at_shutdown=0,lio_pending_at_shutdown=0,strict_rejected=0)
r=check_trace(events,s,t0,{99.,100.,101.},dict(prehistory_count=1,prehistory_epoch=100.))
assert r['closed'] and r['prehistory_epochs']==[100.]
for bad in [events[:-1],events+[events[-1]],[*events[:2],row('bracket_gap',100.,t0,-1,t0),*events[3:]],[*events[:2],row('no_bracket',100.,t0+.02,-1,t0+.02),*events[3:]]]:
    try:check_trace(bad,s,t0,{99.,100.,101.},dict(prehistory_count=1,prehistory_epoch=100.))
    except AssertionError:pass
    else:raise AssertionError('invalid trace admitted')
print('admission lifecycle audit positive and negative cases PASS')
