"""E02-B3. Compare 10 and 20 cm with a new identical binary for both, no estimator feedback."""
from controlled import build_map,query,run_config
from bags import jeplo
from prepare import read,digest,HERE
from pathlib import Path
import os,json,tempfile
def main(tmp,out):
    d=dict(dataset='D03',experiment='fixed controlled perturbation, leaf size only',promotion=False,formal_accuracy=False,
           reference_generated_seeds=True,gt_used_in_query_deskew=False,online=False,complete=False)
    lock=read(HERE/'resolution-request.json')
    a={};files,gt=jeplo('EIL_Mix',tmp,a)
    d['mapping']=build_map(files,gt,tmp)
    assert digest(tmp/'map.pcd')==lock['map_sha256']
    b={};files,gt=jeplo('EIL_Box',tmp,b)
    d['input_hashes']={'map_session':a,'query_session':b}
    task,truth,counts=query(files,gt,tmp,False)
    assert len(truth)==207
    binary_lock=(out/'binary.sha256').read_text().strip().split()[0]
    for i,mm in enumerate([20,10]):
        run_config(d,tmp,out,task,truth,counts,'D03_leaf'+str(mm),lock['modes'],leaf10=mm==10,binary_lock=binary_lock)
        if i==0:
            for m,r in d['methods'].items():
                assert [r[k] for k in ('accepted','correct','danger')]==lock['expected_20cm'][m]
        d.pop('methods')
    d['complete']=True
    (out/'D03.json').write_text(json.dumps(d,indent=2)+'\n')
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as p:main(Path(p),Path('evidence'))
