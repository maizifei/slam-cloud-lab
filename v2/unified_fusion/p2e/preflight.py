#!/usr/bin/env python3
"""Verify the complete frozen list and data admission receipts (not a replay)."""
import json,os,sys,urllib.request
from pathlib import Path
HERE=Path(__file__).resolve().parent
V2=HERE.parents[1]; LOCK=json.loads((HERE/'regression-lock.json').read_text())
def read(path): return json.loads(Path(path).read_text())
def artifact(a):
    aid=a['artifact_id'];url=f"https://api.github.com/repos/{os.environ['GITHUB_REPOSITORY']}/actions/artifacts/{aid}"
    req=urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN'],'Accept':'application/vnd.github+json'})
    with urllib.request.urlopen(req,timeout=60) as r:x=json.load(r)
    assert x['id']==aid and x['expired'] is False and x['digest'].startswith('sha256:')
    for k,actual in [('run_id',x['workflow_run']['id']),('name',x['name']),('digest',x['digest']),('head_sha',x['workflow_run']['head_sha'])]:
        if k in a:assert a[k]==actual,(aid,k,a[k],actual)
    return dict(artifact_id=aid,run_id=x['workflow_run']['id'],name=x['name'],digest=x['digest'],head_sha=x['workflow_run']['head_sha'],size=x['size_in_bytes'])
def main(ds):
    assert len(LOCK['cases'])==17 and sum(len(c['metrics']) for c in LOCK['cases'])==102
    runtime=artifact(LOCK['runtime']); history=artifact(LOCK['baseline_report'])
    cat=read(V2/'data/catalog.json');c3=V2/'benchmark_pair/c3'
    out=[]
    for c in LOCK['cases']:
        if c['dataset']!=ds:continue
        s=c['sequence'];q=dict(sequence=s,errors=[],metrics=len(c['metrics']),old_strict_pass=c['strict_association_pass'])
        try:
            q['history']=artifact(dict(artifact_id=c['artifact_id'],run_id=c['run_id'],name=c['artifact_name'],digest=c['artifact_sha256'],head_sha=c['head_sha']))
            if ds=='rtk-slam':
                q['route']='historical RTK Q plus cold reconstruction'
                q['qualification']=artifact(read(HERE/'rtk-qualification-lock.json')[s])
            elif ds=='msn-de':
                if s.startswith('03_'):
                    r=read(c3/'msn-campus03-lock.json');assert r['sequence']==s
                    q['route']='Campus03 separate PC2 locked route'
                    assert r['source']['raw_file_sha256'] and r['topics'][1][1]=='sensor_msgs/msg/PointCloud2'
                else:
                    r=read(c3/'msn-source-lock.json')['cases'][s];q['route']='MSN locked open-sky or campus route'
                    assert r['reference_hashes']
                q['qualification']={k:r[k] for k in ('db_sha256','metadata_sha256','topics')}
            else:
                r=read(c3/'i2nav-source-lock.json')['cases'][s]
                assert r['source_manifest_sha256'] and r['files']
                q['source_manifest_sha256']=r['source_manifest_sha256']
                if s=='building00':
                    q['route']='historical CAS cold reconstruction'
                    b=read(V2/'unified_fusion/p2c2/r2-routes.json')['cases'][s]
                    q['qualification']=artifact(dict(artifact_id=b['historical_conversion_artifact'],run_id=b['historical_conversion_run']))
                    q['historical_conversion_metadata_sha256']=b['historical_conversion_metadata_sha256']
                else:
                    q['route']='C3 exact cold conversion'
                    b=read(c3/'i2nav-conversion-lock.json')['cases'][s]
                    q['qualification']=artifact({k:b[k] for k in ('artifact_id','run_id') if k in b})
                    q['conversion_counts']=b['conversion']['counts']
            q['pass']=True
        except Exception as e:q['pass']=False;q['errors'].append(str(e))
        out.append(q)
    assert len(out)=={'rtk-slam':4,'msn-de':5,'i2nav-robot':8}[ds]
    report=dict(stage='P2-E-A',dataset=ds,runtime=runtime,historical_report=history,cases=out,pass_metadata=all(x['pass'] for x in out),raw_sensor_replay=False,promotion=False)
    Path('preflight.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['pass_metadata'] else 2
if __name__=='__main__':sys.exit(main(sys.argv[1]))
