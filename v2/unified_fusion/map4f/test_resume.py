"""Deterministic network-failure simulation, no dataset access."""
import hashlib,tempfile
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
from resume_d04 import acquire_one
data=b'exact source bytes' * 100;lock=dict(size=len(data),sha256=hashlib.sha256(data).hexdigest())
def trial(fallback):
    with tempfile.TemporaryDirectory() as t:
        p=Path(t)/'outdoor_hard_01a.zip';calls=[]
        def curl(args,check):
            resume='--continue-at' in args;calls.append(resume)
            if len(calls)==1:p.write_bytes(data[:300]);return SimpleNamespace(returncode=28)
            if len(calls)==2 and fallback:
                assert resume and p.read_bytes()==data[:300];return SimpleNamespace(returncode=33)
            if not fallback:assert resume and p.read_bytes()==data[:300];p.write_bytes(p.read_bytes()+data[300:])
            else:assert not resume and not p.exists();p.write_bytes(data)
            return SimpleNamespace(returncode=0)
        with patch('resume_d04.subprocess.run',curl),patch('resume_d04.time.sleep',lambda *_:None):
            assert acquire_one(Path(t),p.name,lock).read_bytes()==data
        assert calls==([False,True,False] if fallback else [False,True])
trial(False);trial(True);print('resume and explicit range refusal fallback pass')
