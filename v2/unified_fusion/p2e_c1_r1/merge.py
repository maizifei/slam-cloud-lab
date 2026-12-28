#!/usr/bin/env python3
"""Merge one locked C1 gap without changing the candidate or acceptance gates."""
import json,os,sys,urllib.request
from pathlib import Path
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p2e_c1'))
from summary import identity,one,read
from attest import sha,L
LOCK=read(H/'lock.json')
def metadata():
    url='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(LOCK['artifact']['id'])
    with urllib.request.urlopen(urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:a=json.load(r)
    actual=dict(id=a['id'],name=a['name'],digest=a['digest'],size_in_bytes=a['size_in_bytes'],expired=a['expired'],run_id=a['workflow_run']['id'],head_sha=a['workflow_run']['head_sha'])
    assert actual==LOCK['artifact'] and not actual['expired'],actual
    Path('c1-summary-metadata.json').write_text(json.dumps(actual,indent=2)+'\n')
def prior():
    p=Path('c1-summary')
    assert {x.name for x in p.iterdir()}==set(LOCK['files'])
    for k,h in LOCK['files'].items():assert sha(p/k)==h,('changed C1 member',k)
    s=read(p/'p2e-c1-summary.json')
    assert s['stage']=='P2-E-C1' and s['runtime_artifact']==L['runtime']['artifact']
    rows=s['cases']
    assert len(rows)==len({r['sequence'] for r in rows})==s['expected']==17
    assert s['passed']==sum(r['pass_case'] for r in rows)==16
    assert [(r['dataset'],r['sequence']) for r in rows if not r['pass_case']]==[('i2nav-robot','building02')]
    assert s['actual_future_lio_enqueued']==4 and s['actual_future_branch_exercised']
    assert not s['same_runtime_coverage'] and not s['freeze_ready'] and not s['promotion']
    return s
def merge():
    s=prior()
    assert read('c1-summary-metadata.json')==LOCK['artifact']
    p=Path('results/building02')
    z=dict(sequence='building02',dataset='i2nav-robot',pass_case=False,provenance='C1-R1 exact frozen R4 runtime')
    try:
        assert os.environ['REPLAY_RESULT']=='success',os.environ['REPLAY_RESULT']
        identity(p,'i2nav')
        assert read(one(p,'c1-runtime-metadata.json'))==L['runtime']['artifact']
        r=read(one(p,'p2e-b1-r4.json'));assert r['sequence']=='building02'
        a=r['r3_report']['original_lifecycle_report']
        z.update(pass_case=r['pass'] and all(r['checks'].values()),historical_accuracy=a['historical_accuracy'],factor_counts=a['strict_factors']['counts'],future_lio_lifecycle=r['future_lio_lifecycle'],metric_deltas_m=a['metric_deltas_m'])
        assert z['pass_case'],r['checks']
        disk=read(one(p,'disk-budget.json'))
        assert disk['free_before_download']>disk['required_bytes']
        assert disk['free_after_download']>disk['locked_normalized_bytes']+disk['additional_headroom_bytes']
        assert disk['free_before_conversion']>disk['locked_normalized_bytes']+10*1024**3
        z['disk_budget']=disk
    except Exception as e:
        z.update(pass_case=False,error=repr(e))
    rows=[z if r['sequence']=='building02' else r for r in s['cases']]
    assert [r for r in rows if r['sequence']!='building02']==[r for r in s['cases'] if r['sequence']!='building02']
    passed=sum(r['pass_case'] for r in rows)
    deferred=sum(r.get('future_lio_lifecycle',{}).get('enqueued',0) for r in rows if r['pass_case'])
    out=dict(stage='P2-E-C1-R1',runtime_artifact=s['runtime_artifact'],prior_summary=LOCK['artifact'],prior_summary_members=LOCK['files'],prior_building02_failure=next(r for r in s['cases'] if r['sequence']=='building02'),cases=rows,expected=17,passed=passed,same_runtime_coverage=passed==17,actual_future_lio_enqueued=deferred,actual_future_branch_exercised=deferred>0,full_17_case_admission=False,freeze_ready=False,promotion=False,notes='The 16 prior rows are preserved exactly; 17/17 if and only if Building02 passes. Explicit C2 review remains mandatory.')
    Path('p2e-c1-r1-summary.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:v for k,v in out.items() if k!='cases'},indent=2))
    print(json.dumps(z,indent=2))
    return 0 if passed==17 and deferred>0 else 2
if __name__=='__main__':
    if sys.argv[1]=='metadata':metadata()
    elif sys.argv[1]=='merge':sys.exit(merge())
    else:raise ValueError(sys.argv[1])
