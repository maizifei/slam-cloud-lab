#!/usr/bin/env python3
from pathlib import Path
import sys
def rewrite(p):
    p=Path(p);s=p.read_text()
    for a,b in [
        ("'C00','C10','C01','C11'","'P00','P01'"),
        ('"C00","C10","C01","C11"','"P00","P01"'),
        ('C00','P00')]:
        s=s.replace(a,b)
    assert 'C10' not in s and 'C11' not in s and 'C01' not in s,p
    p.write_text(s)
for p in ['experiments/run13e2c/audit.py','experiments/run13e2c/audit_gate.py',
          'experiments/run13e2c/compare_msn.py','experiments/run13e2c/quality_msn.py',
          'experiments/run13e2c/reference_attitude.py','experiments/run13rp1/compare_rtk.py',
          'experiments/run13rp1/receipts.py']:
    rewrite(p)
p=Path('experiments/run13e2c/factorial.py');s=p.read_text()
marker='def factor_counts(d):'
assert s.count(marker)==1
p.write_text(Path('experiments/run13rp3/pair_contract.py').read_text()+'\n'+marker+s.split(marker)[1])
p=Path('scripts/replay.sh');s=p.read_text()
assert s.count('in C00)')==1 and s.count('C01)')==1
s=s.replace('in C00)','in C00|P00)').replace('C01)','C01|P01)')
p.write_text(s)
