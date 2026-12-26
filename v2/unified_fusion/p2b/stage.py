#!/usr/bin/env python3
"""Stage owned candidate sources + canonical Gate; do not rewrite algorithm C++."""
import hashlib,json,shutil,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
CONTROL=HERE.parents[2]
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def require(x,msg):
    if not x: raise ValueError(msg)
def stage(dest,receipt):
    require(not dest.exists(),'refuse existing candidate package')
    gate=CONTROL/'v2/algorithm/gnss_quality.h'
    locks=json.loads((HERE/'source-lock.json').read_text())
    require(digest(gate)==locks['canonical_gate_sha256'],'canonical Gate changed; review required')
    actual={str(p.relative_to(HERE)):digest(p) for p in sorted((HERE/'runtime').rglob('*')) if p.is_file()}
    require(actual==locks['runtime'],'unreviewed runtime source change')
    for n,h in locks['frozen_fixtures'].items(): require(digest(HERE/n)==h,'fixture changed: '+n)
    shutil.copytree(HERE/'runtime',dest)
    shutil.copyfile(gate,dest/'src/gnss_quality.h')
    files={str(p.relative_to(dest)):digest(p) for p in sorted(dest.rglob('*')) if p.is_file()}
    receipt.parent.mkdir(parents=True,exist_ok=True)
    receipt.write_text(json.dumps({'source_files':files,'canonical_gate_sha256':digest(gate),'candidate_owns_cpp':True,'promotion':False},indent=2)+'\n')
if __name__=='__main__':stage(*map(Path,sys.argv[1:]))
