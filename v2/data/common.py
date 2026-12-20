"""Data-only contracts. Paths below are relative to an isolated data workspace."""
import hashlib
import json
import os
import pathlib
import shutil
import subprocess

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
P = pathlib.Path

def read(path):
    return json.loads(P(path).read_text())

def write(path, obj):
    p = P(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(obj, indent=2, sort_keys=True, allow_nan=False)+'\n')

def digest(path):
    with P(path).open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()

def canonical(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(',', ':')).encode()).hexdigest()

def require(condition, msg):
    if not condition:
        raise ValueError(msg)

def run(*cmd, **kwargs):
    subprocess.run([str(x) for x in cmd], check=True, **kwargs)

def verify_files(root, hashes, exact=False):
    root = P(root).resolve()
    for name, h in hashes.items():
        p = root/name
        require(not P(name).is_absolute() and '..' not in P(name).parts and p.resolve().is_relative_to(root) and not p.is_symlink(), 'unsafe file path')
        require(p.is_file() and digest(p) == h, 'hash mismatch: '+name)
    if exact:
        require(set(hashes) == {str(x.relative_to(root)) for x in root.rglob('*') if x.is_file() and str(x.relative_to(root)) != 'bundle-manifest.json'}, 'bundle member mismatch')

def require_space(n):
    require(shutil.disk_usage('.').free >= n, 'insufficient free disk')

def case(dataset, seq):
    d = read(HERE/'catalog.json')['datasets'][dataset]
    s = d['sequences'][seq]
    require(d['provider'] in ('huggingface','kaggle','onedrive-rclone'), 'unknown provider')
    require(d['normalizer'] in ('rtk-slam','msn-de','i2nav-robot'), 'unknown normalizer')
    spec=dict(dataset=dataset, sequence=seq, **{k:v for k,v in d.items() if k!='sequences'}, sequence_lock=s)
    # Hash code, dataset lock, and frozen conversion snapshot; not experiment/algorithm code.
    code={x.name:digest(x) for x in sorted([*HERE.glob('*.py'),*HERE.glob('*.sh')]) if not x.name.startswith('test_')}
    if d['provider']=='kaggle':
        code.update({x:digest(ROOT/'datasets/evidence/2026-12-19/msn-inventory'/x) for x in ('volume_manifest.json','archive_members.json')})
    spec['contract_key']=canonical({'spec':spec,'code':code})
    return spec

def plan(request):
    require(set(request)=={'experiment_id','cases'}, 'unknown request keys')
    require(request['experiment_id'].startswith('V2-P1-06-'), 'invalid experiment id')
    rows=[]; ids=set()
    require(bool(request['cases']), 'empty request')
    for item in request['cases']:
        require(set(item)=={'dataset','sequence','mode'}, 'invalid case')
        require(item['mode'] in ('cold','recover'), 'invalid mode')
        s=case(item['dataset'],item['sequence'])
        k=item['dataset']+'--'+item['sequence']
        require(k not in ids,'duplicate case');ids.add(k)
        rows.append(dict(id=k,**item,snapshot=s['snapshot'],provider=s['provider'],normalizer=s['normalizer'],key=s['contract_key'], normalized_cache_key=s['source'].get('normalized_cache_key',''), reduced_cache_key=s['source'].get('reduced_cache_key',''), legacy_artifact=s['source'].get('normalized_artifact','')))
    return dict(experiment_id=request['experiment_id'],cases=rows,algorithm_build=False,promotion=False)
