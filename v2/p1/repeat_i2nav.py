""" compare two historical frozen legacy runs; strictly verify input and source lock. """
import json, shutil,sys
from pathlib import Path
from compare import main
root=Path(sys.argv[1]);out=Path(sys.argv[2]);out.mkdir(parents=True,exist_ok=True)
a=root/'A-legacy-pair';b=root/'P0-legacy-recovery';prep=root/'P0-input'
def one(p,n):
    f=list(p.rglob(n));assert len(f)==1,(p,n,f);return f[0]
da=a/'pair/legacy';db=one(b,'gnss_quality.csv').parent
hash_a=json.loads((a/'pair/sha256.json').read_text());hash_b=json.loads(one(prep,'sha256.json').read_text())
assert hash_a==hash_b,'normalized source hashes differ'
ra=one(a,'source-revisions.txt').read_text().splitlines();rb=one(b,'source-revisions.txt').read_text().splitlines()
assert sorted(ra)==sorted(rb),'upstream revisions differ'
for d in (da,db):
    r=json.loads((d/'runtime.json').read_text());assert r['mode']=='full' and r['rate']==2 and r['variant']=='recovery'
(out/'provenance.json').write_text(json.dumps({'same_normalized_inputs':True,'same_upstream_revisions':True,'source_revisions':ra,'scope':'cross-run legacy at identical recipe and replay rate (different runner/time), not exact same host','source_artifacts':json.loads(Path(__file__).with_name('i2nav-repeat.json').read_text())['source_artifacts']},indent=2)+'\n')
(out/'legacy').symlink_to(da.resolve(),target_is_directory=True)
(out/'shared').symlink_to(db.resolve(),target_is_directory=True)
shutil.copyfile(a/'pair/resolved-plan.json',out/'resolved-plan.json')
# Compatibility report may intentionally fail one or more thresholds: this diagnostic job
# succeeds if a complete comparison is made, not if it passes compatibility.
rc=main(out,'i2nav-robot',same_version=True)
d=json.loads((out/'comparison.json').read_text());assert 'error' not in d
print('Same-version diagnostic compatibility status:',rc)
(out/'legacy').unlink();(out/'shared').unlink()
