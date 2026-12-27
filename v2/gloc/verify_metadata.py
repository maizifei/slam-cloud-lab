"""Verify exact historical artifact identity before restoring."""
import json,os,pathlib,sys,urllib.request
P=pathlib.Path
lock=json.loads((P(__file__).resolve().parents[1]/'unified_fusion/map0/assets-lock.json').read_text())
out=P(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
result={}
for k in ('full','source','source_preflight'):
    x=lock['artifacts'][k]
    u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
    req=urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GITHUB_TOKEN'],'Accept':'application/vnd.github+json','User-Agent':'gloc-0'})
    with urllib.request.urlopen(req,timeout=30) as f:d=json.load(f)
    assert d['id']==x['id'] and d['name']==x['name'] and d['workflow_run']['id']==x['run'] and d['size_in_bytes']==x['bytes'] and d['digest']==x['digest'] and not d['expired'], k
    result[k]={v:d.get(v) for v in ['id','name','digest','size_in_bytes','expires_at']}
(out/'artifact-metadata.json').write_text(json.dumps(result,indent=2))
