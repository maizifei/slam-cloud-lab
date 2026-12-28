import sys
from pathlib import Path
from receipt import read,write,tree,sha
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'p3a'))
from verify import freeze,LOCK
def main(prior,new,out):
 prior,new=Path(prior),Path(new);l=read(H/'lock.json')
 tree(l['prior_summary'],prior);f=freeze();p=read(prior/'p3a-summary.json')
 assert p['runtime']==f['candidate_runtime'] and p['expected']==8 and p['passed']==7 and not p['formal_new_dataset_accuracy_admission']
 a=p['cases'];assert len(a)==8 and sum(c['passed'] for c in a)==7
 old=next(c for c in a if c['dataset']=='fpv2' and c['arm']=='off')
 assert not old['passed']
 rr=read(new/'replay/r1-report.json');b=read(new/'runtime-before/runtime-binaries.json');c=read(new/'runtime-after/runtime-binaries.json')
 assert b==c and b['executables']==f['executables'] and sha(new/'runtime-before/runtime-binaries.json')==read(H.parent/'p2e_c1/lock.json')['runtime']['files']['runtime-binaries.json']
 assert rr['arm']=='off' and not rr['formal_admission'] and rr['passed'] and all(rr['checks'].values())
 rec=next(x for x in a if x['dataset']=='fpv2' and x['arm']=='recovery')
 x=dict(dataset='fpv2',sequence='ugv_transition00',arm='off',passed=True,report=rr,intake=read(new/'data-intake.json'),lio_sha256=sha(new/'replay/C00/lio_local.tum'))
 assert x['intake']==rec['intake'] and x['lio_sha256']==rec['lio_sha256']
 assert p['paired_mag4d_diagnostic']==read(prior/'evidence/mag4d-paired.json') and p['paired_mag4d_diagnostic']['passed']
 assert all(c['passed'] for c in a if c is not old)
 p.update(stage='P3-A-R1',passed=8,recorded_hf_functional_pass=True,cases=[x if c is old else c for c in a],reused_exact_7=True,prior_summary=l['prior_summary']['artifact'],prior_failed_off=old)
 write(out,p);print('PASS 8/8 recorded HF; seven exact prior rows unchanged; no formal admission')
if __name__=='__main__':main(*sys.argv[1:])
