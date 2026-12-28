"""Representative-only map-disabled comparison, no formal full-scope promotion."""
import math,sys
from pathlib import Path
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
from receipt import read,write,tree,sha
def single(root,name,parent=None):
 a=[p for p in root.rglob(name) if parent is None or p.parent.name==parent]
 assert len(a)==1,(root,name,parent,a);return a[0]
def main(root,prior,out):
 root,prior=Path(root),Path(prior);tree(read(U/'p3ar1/lock.json')['prior_summary'],prior)
 p=read(prior/'p3a-summary.json');c2=read(U/'P2_E_C2_LOCAL_RESULTS.json');ref={x['sequence']:x for x in c2['per_case']}
 freeze=read(U/'P2_DEVELOPMENT_FREEZE.json');cases=[]
 for kind,seq in [('native','construction_seq1'),('native','stadtgarten_seq2'),('i2nav','street02'),('circle','no-gnss')]:
  path=root/f'map1b-{kind}-{seq}';z=dict(kind=kind,sequence=seq,passed=False)
  try:
   if kind=='circle':
    b=single(path,'runtime-binaries.json','runtime-before');a=single(path,'runtime-binaries.json','runtime-after')
   else:
    b=single(path,'runtime-binaries.json','candidate-build');a=single(path,'runtime-binaries.json','candidate-after-replay' if kind=='i2nav' else 'runtime-after-replay')
   assert read(a)==read(b) and sha(a)==read(H/'candidate-receipt.json')['runtime_binaries_sha256']
   assert sha(single(path,'runtime-binaries.json','r4-parent'))==read(U/'p2e_c1/lock.json')['runtime']['files']['runtime-binaries.json']
   if kind=='circle':
    r=read(single(path,'report.json','replay'));s=r['summary'];assert all(r['checks'].values()) and r['passed'] and all(s[k]==0 for k in ('gnss_seen','gnss_submitted','global_samples')) and not s['heading_locked']
    assert not r['formal_admission'] and r['input']['arm']=='no_gnss'
    cfg=single(path,'adapter.yaml').read_text();assert 'enable_gnss: false' in cfg and 'enable_map: false' in cfg
    m=r['reference_diagnostic']['full_local']['metrics']['local']['se3']['rmse']
    old=next(x for x in p['cases'] if x['sequence']=='circle' and x['arm']=='no_gnss')['report']
    oldm=old['reference_diagnostic']['full_local']['metrics']['local']['se3']['rmse']
    assert r['factor_counts']==old['factor_counts'] and abs(m-oldm)<=max(.01,.05*oldm)
    z.update(candidate_3d=m,r4_3d=oldm,factor_counts=r['factor_counts'],gnss_callbacks=0,gnss_factors=0)
   else:
    r=read(single(path,'p2e-b1.json'));assert r['pass'] and r['structural_pass']
    if kind=='i2nav':assert read(single(path,'p2e-b1-r4.json'))['pass']
    else:assert read(single(path,'p2e-covariance-run.json'))['integrity_pass']
    m=r['historical_accuracy'];assert m['exact_sample_count'] and m['lio_symmetric_pass'] and m['hf_non_regression_pass']
    d={}
    for arm in ('lio','hf'):
     v=next(x['value'] for x in m['checks'] if x['arm']==arm and x['metric']=='rmse_3d_m');old=ref[seq][arm+'_3d_m'];d[arm]=dict(candidate=v,r4=old,delta=v-old,tolerance=max(.01,.05*old))
     assert math.isfinite(v) and abs(v-old)<=d[arm]['tolerance'],(seq,arm,v,old)
    z.update(metrics=d,original_historical=m)
   z['passed']=True
  except Exception as e:z['error']=repr(e)
  cases.append(z)
 data=dict(stage='Map-1-B',expected=4,passed=sum(x['passed'] for x in cases),cases=cases,representative_equivalence=all(x['passed'] for x in cases),full_17_equivalence=False,live_map=False,promotion=False,production_admission=False);write(out,data);print(data)
 assert data['representative_equivalence']
if __name__=='__main__':main(*sys.argv[1:])
