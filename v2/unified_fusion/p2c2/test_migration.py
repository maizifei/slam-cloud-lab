#!/usr/bin/env python3
"""Local/pre-build code-only tests: the actual HF C++ and sensor replays remain CI gates."""
import json,os,tempfile
from pathlib import Path
from extend_oem7 import extend, predicates, LOCK, main, sha_bytes
os.environ['SEQUENCE']='parking00'
import report
for name in ('measurementName','callingName'):
    old,new=predicates(name)
    source=old+'\n  strict_association();\n}'
    result=extend(source,name)
    assert new in result and 'GNSS_heading' in result and result.replace(f' || {name} == "OEM7_position"','')==source
    for bad in ('',source+source,result,source.replace(f' || {name} == "GNSS_heading"','')):
        try:extend(bad,name)
        except AssertionError:pass
        else:raise AssertionError('extension must refuse drift/replay')
# Test transactional two-file guard separately from the exact frozen digests, using
# synthetic minimal source fixtures. These are not substitutes for the full-source CI gate.
with tempfile.TemporaryDirectory() as td:
    root=Path(td);orig={}
    try:
        for n,f in LOCK['files'].items():
            p=root/f['path'];p.parent.mkdir(parents=True,exist_ok=True)
            content=(f['frozen_predicate']+'\n'+f['marker']+'\n}\n').encode()
            p.write_bytes(content)
            orig[n]=(f['sha256'],content)
            f['sha256']=sha_bytes(content)
        # Deliberately corrupt the second file: neither file may be edited.
        second=LOCK['files']['TimeGraphKeyBuffer.cpp']; target=root/second['path']
        target.write_text('drift')
        try:main(root,root/'receipt.json')
        except AssertionError:pass
        else:raise AssertionError('drift must stop both edits')
        assert (root/LOCK['files']['GraphManager.cpp']['path']).read_bytes()==orig['GraphManager.cpp'][1]
        assert not json.loads((root/'receipt.json').read_text())['patch_pass']
        target.write_bytes(orig['TimeGraphKeyBuffer.cpp'][1])
        main(root,root/'receipt.json')
        q=json.loads((root/'receipt.json').read_text())
        assert q['preflight_pass'] and q['patch_pass'] and all(x['complete_file_identity'] for x in q['files'].values())
    finally:
        for n,(digest,_) in orig.items():LOCK['files'][n]['sha256']=digest
def fixture(raw_oem=True,dt=.01,buffer='buffered'):
    lines=[]
    for name,t in [('LioAbsolute',1000.),('OEM7_position',1001.)]:
        if name!='OEM7_position' or raw_oem:
            lines.append(f'HF_E2BR_ASSOC,{name},{t:.9f},{t+dt:.9f},{dt:.9f},0.025000000,{int(dt<=.025)}')
        lines.append(f'HF_DIAG_FACTOR,{name},{t:.9f},{buffer},{t+dt:.9f},{dt:.9f}')
    return '\n'.join(lines)+'\n'
with tempfile.TemporaryDirectory() as td:
    report.OUT=Path(td)
    (report.OUT/'adapter_summary.json').write_text(json.dumps(dict(lio_submitted=1,gnss_submitted=1)))
    log=report.OUT/'hf.log'
    for data,want in [(fixture(),True),(fixture(False),False),(fixture(dt=.04437),False),(fixture(buffer='association_rejected'),False)]:
        log.write_text(data); assert report.audit_factors()['association_pass']==want
print('PASS: final P2-A three-label predicate (including GNSS_heading) preserved; exact OEM7 extension, missing strict OEM7 audit, outside-25ms and rejected-factor negative cases')
