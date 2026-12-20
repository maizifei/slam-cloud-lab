#!/usr/bin/env python3
"""Namespace-isolate the exact frozen outputs, never reconstruct old logic manually."""
import hashlib
import json
from pathlib import Path
import sys
run13,i2nav,out=map(Path,sys.argv[1:])
legacy={
    'native':(i2nav/'adapter/rtk_hf_adapter/src/gnss_quality.h','50e97ae70fb6c2ca0bd49ffb6c9d2b9137c544465d7237d517a1ac1ab07fd60e'),
    'msn':(run13/'adapter/rtk_hf_adapter/src/gnss_quality.h','cd3ec1ea54cf8f5cc04e6d00e358c2950b8c38f0c64c949079b7fced1a48970c'),
    'i2nav':(i2nav/'i2nav_hf_overlay/src/rtk_hf_adapter/src/gnss_quality.h','c1a169494aef1db5c6fb61cf63e86e5c7b064d9c1246ffeb501c9c12fe2d62e0'),
}
out.mkdir(parents=True,exist_ok=True)
for n,(p,h) in legacy.items():
    data=p.read_bytes()
    assert hashlib.sha256(data).hexdigest()==h, str(p)
    assert data.count(b'namespace rtk_quality {')==1
    (out/f'legacy_{n}.h').write_bytes(data.replace(b'namespace rtk_quality {',f'namespace legacy_{n} {{'.encode()))
(out/'legacy-revisions.json').write_text(json.dumps({n:{'path':str(p),'sha256':h} for n,(p,h) in legacy.items()},indent=2)+'\n')
