#!/usr/bin/env python3
"""Pin the actual successful R2 trace binary. No compilation in R3."""
import hashlib
import json
import os
from pathlib import Path
import sys
import urllib.request

H=Path(__file__).resolve().parent
L=json.loads((H/'runtime-lock.json').read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def metadata(a):
    return dict(artifact_id=a['id'],name=a['name'],digest=a['digest'],
                run_id=a['workflow_run']['id'],head_sha=a['workflow_run']['head_sha'],
                size_in_bytes=a['size_in_bytes'],expired=a['expired'])

def verify(a):
    expected=L['runtime'];actual=metadata(a)
    assert actual==expected and actual['expired'] is False,(expected,actual)
    assert (actual['run_id'],actual['name'])==(52193202860,'p2eb1r1-traced-runtime')
    return actual

def files(root):
    for name,d in L['files'].items():
        assert sha(root/name)==d,('artifact member changed',name)
    assert set(p.name for p in root.iterdir() if p.is_file())==set(L['files'])
    print('R2 artifact manifest and members verified',len(L['files']),flush=True)

if __name__=='__main__':
    if sys.argv[1]=='metadata':
        url='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(L['runtime']['artifact_id'])
        with urllib.request.urlopen(urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:
            a=json.load(r)
        actual=verify(a)
        p=Path(sys.argv[2]);p.parent.mkdir(parents=True,exist_ok=True)
        p.write_text(json.dumps(actual,indent=2)+'\n')
    elif sys.argv[1]=='files':files(Path(sys.argv[2]))
    else:raise ValueError(sys.argv[1])
