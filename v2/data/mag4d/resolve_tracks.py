"""Read-only track discovery and plan routing; no legacy recipe mutation."""
import json,sys
from pathlib import Path
import resolve_execute as mag
legacy=mag.legacy
ROOT=mag.ROOT
def resolve(req):
    legacy.fields(req,['schema_version','experiment_id','profile','purpose','mode','datasets'],'request')
    legacy.require(req['mode']=='plan_only','mixed/track planner is plan-only')
    legacy.require(type(req['datasets']) is list and bool(req['datasets']),'datasets required')
    legacy.identifiers([s['id'] for s in req['datasets']],'dataset IDs')
    groups=[]
    for s in req['datasets']:
        q={**req,'datasets':[s]}
        if s['id']!='mag4d':
            p=legacy.resolve(q,legacy.read(ROOT/'v2/catalog.json'))
        elif req['profile']=='lio_gnss_hf':
            p=mag.resolve(q)
        else:
            legacy.require(req['profile']=='lio','unqualified profile')
            d=legacy.read(Path(__file__).with_name('track-registration.json'))
            legacy.fields(s,['id','baseline_sha','candidate_sha','gnss_hz','playback_rate','sequences','variants'],'dataset')
            legacy.require(s['baseline_sha']==s['candidate_sha']=='402bd789ce6c143017d65b5b45aecb211a3d3936','snapshot mismatch')
            legacy.require(s['gnss_hz']==0 and s['playback_rate']==1 and s['variants']==['diagnostic_baseline'],'LIO parameters')
            legacy.identifiers(s['sequences'],'sequences')
            t=d['tracks']['lio']['sequences']
            legacy.require(set(s['sequences'])<=set(t),'unqualified sequence')
            p=dict(cases=[dict(dataset='mag4d',sequence=n,variant='diagnostic_baseline',qualification=t[n],execute_enabled=False) for n in s['sequences']],catalog_sha256=legacy.digest(legacy.canonical(d)))
        groups.append(p)
    p=dict(schema_version=2,experiment_id=req['experiment_id'],profile=req['profile'],mode='plan_only',groups=groups,case_count=sum(len(g['cases']) for g in groups),request_sha256=legacy.digest(legacy.canonical(req)),promotion='never automatic')
    p['plan_sha256']=legacy.digest(legacy.canonical(p))
    return p
if __name__=='__main__':
    p=Path(sys.argv[1]);r=legacy.read(p);legacy.require(p.stem==r['experiment_id'],'filename mismatch')
    print(json.dumps(resolve(r),indent=2))
