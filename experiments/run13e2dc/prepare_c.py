#!/usr/bin/env python3
"""After B's runtime adaptation, specifically adapt existing Campus scoring."""
from pathlib import Path
for name in ('compare_msn.py','quality_msn.py'):
    p=Path('experiments/run13e2c')/name
    s=p.read_text()
    for a,b in [('C00','D00'),('C10','D10'),('C01','D20'),('C11','D30')]:
        assert a in s,(p,a)
        s=s.replace(a,b)
    assert s.count("pathlib.Path('evidence/run13e2c')")==1
    s=s.replace("pathlib.Path('evidence/run13e2c')","pathlib.Path('evidence/run13e2dc')")
    p.write_text(s)
