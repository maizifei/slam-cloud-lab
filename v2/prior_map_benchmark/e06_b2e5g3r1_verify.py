"""Independent replay of evidence-only G3 score; byte-lock each input and compare control results."""
import sys,math
from pathlib import Path
from e06_b2d2c_audit import read,sha
from e06_b2e5g3_score import main as score
def main(root):
    lock=read(Path(__file__).parent/'e06-b2-e5-g3-r1-request.json')
    for dir,files in lock['file_locks'].items():
        for f,h in files.items():assert sha(root/dir/f)==h,(dir,f)
    out=root/'evaluator-score';score(root/'lio',root/'map',root/'evaluator',out);x=read(out/'result.json');control=lock['control']
    assert x['transport_gate'] and x['native_manifest_semantic_equal'] and x['expected']==5119 and x['common']==control['common']
    for key,v in control['metrics'].items():
        for k,n in v.items():
            if isinstance(n,int):assert x[key][k]==n,(key,k,x[key][k],n)
            else:assert math.isclose(x[key][k],n,rel_tol=1e-9,abs_tol=1e-9),(key,k,x[key][k],n)
    (out/'verification.txt').write_text('All pinned actual inputs byte-identical; semantic manifest equality, exact counts, independent metric reproduction passed.\n')
if __name__=='__main__':main(Path(sys.argv[1]))
