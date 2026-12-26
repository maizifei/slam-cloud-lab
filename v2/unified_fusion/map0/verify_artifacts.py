#!/usr/bin/env python3
"""Verify numeric IDs using the GitHub metadata API, then route to official artifact action."""
import json,os,pathlib,re,sys,urllib.request
from audit_construction import LOCK,write
out=pathlib.Path(sys.argv[1]);r={}
try:
    for alias,x in LOCK['artifacts'].items():
        u='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(x['id'])
        with urllib.request.urlopen(urllib.request.Request(u,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as f:m=json.load(f)
        assert m['id']==x['id'] and m['digest']==x['digest'] and m['size_in_bytes']==x['bytes'] and not m['expired'],alias
        run=m['workflow_run']['id'];name=m['name']
        if 'run' in x:assert run==x['run'] and name==x['name']
        assert isinstance(run,int) and re.fullmatch(r'[a-zA-Z0-9_.-]+',name),alias
        r[alias]=dict(id=m['id'],run=run,name=name,digest=m['digest'],bytes=m['size_in_bytes'])
        print(alias,run,name,flush=True)
        with open(os.environ['GITHUB_OUTPUT'],'a') as f:f.write(f'run_{alias}={run}\nname_{alias}={name}\n')
finally:
    write(out,dict(stage='Map-0-A-R1',verified=r,complete=len(r)==len(LOCK['artifacts']),promotion=False))
assert len(r)==len(LOCK['artifacts'])
