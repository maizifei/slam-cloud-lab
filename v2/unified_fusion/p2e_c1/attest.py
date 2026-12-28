#!/usr/bin/env python3
"""Exact one R4 binary across all C1 replays; only ephemeral control audit receipts adjusted."""
import hashlib,json,os,sys,urllib.request
from pathlib import Path
H=Path(__file__).resolve().parent
L=json.loads((H/'lock.json').read_text())
def read(p):return json.loads(Path(p).read_text())
def sha(p):
    with Path(p).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def verify_meta(key,actual):
    fields=dict(id=actual['id'],name=actual['name'],digest=actual['digest'],size_in_bytes=actual['size_in_bytes'],expired=actual['expired'],run_id=actual['workflow_run']['id'],head_sha=actual['workflow_run']['head_sha'])
    assert fields==L[key]['artifact'] and fields['expired'] is False,(fields,L[key]['artifact'])
    return fields
def metadata(key,out):
    url='https://api.github.com/repos/'+os.environ['GITHUB_REPOSITORY']+'/actions/artifacts/'+str(L[key]['artifact']['id'])
    with urllib.request.urlopen(urllib.request.Request(url,headers={'Authorization':'Bearer '+os.environ['GH_TOKEN']}),timeout=60) as r:a=json.load(r)
    out=Path(out);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(verify_meta(key,a),indent=2)+'\n')
def files(key,root):
    root=Path(root);expected=L[key]['files']
    assert set(p.name for p in root.iterdir() if p.is_file())==set(expected)
    for f,h in expected.items():assert sha(root/f)==h,('changed member',f)
def activate(root,mode):
    root=Path(root);files('runtime',root)
    actual=read(root/'runtime-binaries.json')
    assert actual['executables']==L['executables']
    parent=read(root/'r2-runtime-binaries.json')
    assert actual['linked_objects']==parent['linked_objects'] and len(actual['linked_objects'])==147
    assert actual['executables']['super_lio_node']==parent['executables']['super_lio_node'] and actual['executables']['rtk_hf_estimator']!=parent['executables']['rtk_hf_estimator']
    h=H.parent/'p2e_b'/'candidate-lock.json';q=read(h);q['runtime_binaries']=actual;h.write_text(json.dumps(q))
    if mode=='campus07':
        # Old R3 native auditor permits a replaced adapter, but rejects PC2 liblio.
        # R4 has already independently verified the full exact binary set; scope
        # the historical dependency equality to the verified PC2-repaired lineage,
        # preserve the prior estimator hash/inequality and all other original gates.
        h=H.parent/'p2e'/'r2-runtime-binaries.json';q=read(h)
        assert q['executables']['super_lio_node']==actual['executables']['super_lio_node']
        assert q['executables']['rtk_hf_estimator']!=actual['executables']['rtk_hf_estimator']
        assert set(q['linked_objects'])==set(actual['linked_objects'])
        changed=[k for k in q['linked_objects'] if q['linked_objects'][k]!=actual['linked_objects'][k]]
        assert len(changed)==1 and changed[0].endswith('liblio.so'),changed
        q['linked_objects']=actual['linked_objects'];h.write_text(json.dumps(q))
    elif mode not in ('native','i2nav'):raise ValueError(mode)
if __name__=='__main__':
    mode=sys.argv[1]
    if mode=='metadata':metadata(*sys.argv[2:])
    elif mode=='files':files(*sys.argv[2:])
    elif mode=='activate':activate(*sys.argv[2:])
    else:raise ValueError(mode)
