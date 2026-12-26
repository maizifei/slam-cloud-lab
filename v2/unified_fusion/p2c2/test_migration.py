#!/usr/bin/env python3
"""Local/pre-build code-only tests: the actual HF C++ and sensor replays remain CI gates."""
import json,os,tempfile
from pathlib import Path
from extend_oem7 import extend
os.environ['SEQUENCE']='parking00'
import report
for name in ('measurementName','callingName'):
    source=f'if ({name} == "LioAbsolute" || {name} == "GNSS_fixed") {{\n  strict_association();\n}}'
    result=extend(source,name)
    assert 'OEM7_position' in result and result.replace(f' || {name} == "OEM7_position"','')==source
    for bad in ('',source+source,result):
        try:extend(bad,name)
        except AssertionError:pass
        else:raise AssertionError('extension must refuse drift/replay')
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
print('PASS: exact label extension, missing strict OEM7 audit, outside-25ms and rejected-factor negative cases')
