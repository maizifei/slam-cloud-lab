#!/usr/bin/env python3
"""Hash actual ELF executables and linked shared objects, no source-only identity claim."""
import hashlib,json,re,subprocess,sys
from pathlib import Path
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def pkg(name,exe):
    prefix=subprocess.check_output(['ros2','pkg','prefix',name],text=True).strip()
    return (Path(prefix)/'lib'/name/exe).resolve()
def receipt(out):
    out.mkdir(parents=True,exist_ok=True)
    bins={'rtk_hf_estimator':pkg('rtk_hf_adapter','rtk_hf_estimator'),'super_lio_node':pkg('super_lio','super_lio_node')}
    deps={}
    for n,p in bins.items():
        text=subprocess.check_output(['ldd',str(p)],text=True)
        assert 'not found' not in text,text
        (out/(n+'.ldd.txt')).write_text(text)
        for line in text.splitlines():
            m=re.search(r'^\s*(\S+)\s+=>\s+(/\S+)\s+\(',line)
            if not m:continue
            soname,path=m.groups();s=Path(path).resolve()
            item={'sha256':digest(s),'path':str(s)}
            assert soname not in deps or deps[soname]==item
            deps[soname]=item
    assert any('holistic_fusion' in k for k in deps),list(deps)
    assert any('gtsam' in k.lower() for k in deps),list(deps)
    h={n:digest(p) for n,p in bins.items()}
    (out/'binary-sha256.txt').write_text(''.join(f'{h[n]}  {p}\n' for n,p in bins.items()))
    (out/'runtime-binaries.json').write_text(json.dumps({'executables':h,'linked_objects':deps},indent=2)+'\n')
if __name__=='__main__':receipt(Path(sys.argv[1]))
