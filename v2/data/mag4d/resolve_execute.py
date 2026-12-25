"""Branch-local plan adapter; legacy resolver and frozen recipes remain unchanged."""
import sys,json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'v2'))
import resolve as legacy
def resolve(req):
    d=legacy.read(Path(__file__).with_name('native-registration-execute.json'))
    legacy.fields(req,['schema_version','experiment_id','profile','purpose','mode','datasets'],'request')
    legacy.require(req['schema_version']==2 and legacy.ID.fullmatch(req['experiment_id']) and 1<=len(req['purpose'])<=500,'request identity')
    legacy.require(req['mode'] in ('plan_only','execute'),'candidate execution not enabled')
    legacy.require(req['profile']==d['profile'],'profile not qualified')
    legacy.require(len(req['datasets'])==1,'candidate-only plan')
    s=req['datasets'][0]
    legacy.fields(s,['id','baseline_sha','candidate_sha','gnss_hz','playback_rate','sequences','variants'],'dataset')
    legacy.require(s['id']==d['id'] and s['baseline_sha']==s['candidate_sha']==d['snapshot'],'snapshot mismatch')
    legacy.require(s['gnss_hz']==d['gnss_hz'] and s['playback_rate']==d['playback_rate'],'rate mismatch')
    legacy.identifiers(s['sequences'],'sequences')
    legacy.require(set(s['sequences'])<=set(d['sequences']) and s['variants']==[d['variant']],'unqualified case')
    cases=[dict(dataset=d['id'],sequence=n,variant=d['variant'],source_sha=d['snapshot'],reference=d['reference'],**d['runtime'][n]) for n in s['sequences']]
    p=dict(schema_version=2,experiment_id=req['experiment_id'],mode=req['mode'],profile=req['profile'],cases=cases,case_count=len(cases),qualification_run=d['qualification_run'],request_sha256=legacy.digest(legacy.canonical(req)),catalog_sha256=legacy.digest(legacy.canonical(d)),promotion='never automatic')
    p['plan_sha256']=legacy.digest(legacy.canonical(p))
    return p
if __name__=='__main__':
    p=Path(sys.argv[1]);r=legacy.read(p);legacy.require(p.stem==r['experiment_id'],'filename mismatch')
    print(json.dumps(resolve(r),indent=2))
