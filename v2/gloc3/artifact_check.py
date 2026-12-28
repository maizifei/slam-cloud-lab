"""Check immutable prior-run metadata before download; no secrets persisted."""
import json,os,sys,urllib.request
from pathlib import Path
cfg=json.loads((Path(__file__).parent/'source-lock.json').read_text())
mode,kind=sys.argv[1:3];x=cfg[mode][kind]
u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
r=urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN'],'Accept':'application/vnd.github+json','User-Agent':'gloc3'})
with urllib.request.urlopen(r,timeout=30) as f:d=json.load(f)
assert d['id']==x['id'] and d['name']==x['name'] and d['workflow_run']['id']==cfg['previous_run'] and not d['expired']
assert d['digest']=='sha256:'+x['sha256']
print('verified',mode,kind,x['id'],d['digest'])
