"""Config-only GNSS arms. Same frozen CDR and frozen HF core."""
import sys,shutil
from pathlib import Path
import yaml
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4u'))
import runtime as u
from runtime import p,read,write,sha
def prepare(name,tapes,out):
    changes={'G-sigma050':[u.VARIANTS['G-sigma050']], 'G-sigma050-recovery':list(u.VARIANTS.values())}[name]
    src=tapes/'G-native';o=out/'arm';assert not o.exists()
    a=read(tapes/'prepare-report.json');q=read(src/'input.json')
    assert p.fingerprint(p.rows(src/'bag'))==q and p.compact(q)==a['bags']['G-native'] and a['shared_imu_lio_exact']
    shutil.move(str(src),str(o));cfg=yaml.safe_load((o/'adapter.yaml').read_text());c=cfg['/rtk_hf_estimator']['ros__parameters']['adapter']
    assert c['enable_gnss'] and not c['enable_map']
    for k,old,new in changes:assert c[k]==old;c[k]=new
    (o/'adapter.yaml').write_text(yaml.safe_dump(cfg));assert sha(o/'core.yaml')==a['core_sha256']
    write(out/'variant.json',dict(variant=name,changes=changes,core_sha256=a['core_sha256'],input_fingerprints=p.compact(q),same_exact_original_reconstructed_CDR=True,formal_accuracy=False,promotion=False))
def audit(seq,o,out):
    if seq=='seq1':u.source_audit(o,out)
    else:u.variant_audit(o,out)
    assert read(out/'report.json')['input_fingerprints']==read(out/'variant.json')['input_fingerprints']
if __name__=='__main__':
    mode,*a=sys.argv[1:]
    if mode=='prepare':prepare(a[0],*map(Path,a[1:]))
    elif mode=='audit':audit(a[0],*map(Path,a[1:]))
    else:raise ValueError(mode)
