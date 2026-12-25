"""Qualification-only LIO execution plan, not public promotion."""
import sys,json
from pathlib import Path
import resolve_tracks as tracks
r=tracks.legacy.read(Path(sys.argv[1]))
tracks.legacy.require(Path(sys.argv[1]).stem==r['experiment_id'] and r['mode']=='execute' and r['profile']=='lio','invalid qualification request')
p=tracks.resolve({**r,'mode':'plan_only'})
counts={'library_day_fwd_03':(1634,32688),'campus_day_fwd_01':(12039,240805),'circle_day_fwd_rev_06':(7631,152603)}
cases=[{**c,'scans':counts[c['sequence']][0],'imu':counts[c['sequence']][1]} for g in p['groups'] for c in g['cases']]
assert all(c['dataset']=='mag4d' for c in cases)
q=dict(mode='execute',qualification_only=True,cases=cases,request_sha256=tracks.legacy.digest(tracks.legacy.canonical(r)),discovery_plan_sha256=p['plan_sha256'])
q['plan_sha256']=tracks.legacy.digest(tracks.legacy.canonical(q))
print(json.dumps(q,indent=2))
