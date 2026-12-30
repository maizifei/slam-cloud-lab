"""H3 mechanism control on B1 instrumented tape, not old A2 archive."""
import sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4c'))
import hf_control as h
from verify import receipt
def native_inputs(ds,root):
    b=h.read(root/'B1-report.json');r=h.read(root/'receipt.json');m=h.read(root/'full-lio-source-manifest.json');old=h.read(root/'parent-source-manifest.json')
    assert b['stage']=='Map-4-B1' and b['dataset']==r['dataset']==ds and b['raw_tape_identity_verified'] and b['native_body_geometry_observed']
    assert r['complete'] and r['smoke_pass'] and r['tape_sha256']==m['tape_sha256']==old['tape_sha256']
    assert all(m[k]==old[k] for k in ('catalog_sha256','sensor_index_sha256','counts','topics','source_parts'))
    assert not any(r[k] for k in ('map_access','seed_access','reference_access'))
    assert (root/'binary-config.sha256').read_text().split()[0]==r['native_binary_sha256']
    assert h.read(root/'instrument.json')==h.read(U/'map4e'/'INSTRUMENT_LOCK.json')
    # A completed retry's artifact is verified via SHA256SUMS in workflow.
    return r,m
h.native_inputs=native_inputs
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='plan':
        _,_,z=h.plan(a[0],Path(a[1]));print(z)
    elif mode=='prepare':h.prepare(a[0],*map(Path,a[1:]))
    elif mode=='replay':h.replay(Path(a[0]))
    elif mode=='audit':
        o=Path(a[0]);h.audit(o)
        z=h.read(o/'H0-report.json');z.update(stage='Map-4-H3',source='B1 direct instrumented native archive',same_raw_tape_control=True)
        h.write(o/'H3-report.json',z)
