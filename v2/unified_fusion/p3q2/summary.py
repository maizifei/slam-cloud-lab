import json,sys,hashlib,math
from pathlib import Path
H=Path(__file__).resolve().parent
def read(p):return json.loads(Path(p).read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def file(p,n,parent=None):
 q=[x for x in p.rglob(n) if parent is None or x.parent.name==parent];assert len(q)==1,(p,n,parent,q);return q[0]
def main(root,out):
 root=Path(root);a=[]
 for pol in ('legacy_trace','causal_report_history'):
  p=root/('p3q2-'+pol);r=read(file(p,'p3q2-report.json'));assert r['policy']==pol and r['integrity_pass']
  a.append((p,r))
 p,r=a[0];q,s=a[1]
 assert read(file(p,'input-before.json'))==read(file(q,'input-before.json'))
 assert read(file(p,'runtime-binaries.json','candidate-build'))==read(file(q,'runtime-binaries.json','candidate-build'))
 lp=file(p,'lio_local.tum','i2nav-b2');lq=file(q,'lio_local.tum','i2nav-b2')
 x=[list(map(float,v.split())) for v in lp.read_text().splitlines() if v.strip()];y=[list(map(float,v.split())) for v in lq.read_text().splitlines() if v.strip()]
 assert len(x)==len(y)>100 and all(a[0]==b[0] and len(a)==len(b)==8 for a,b in zip(x,y))
 max_lio=max(math.dist(a[1:4],b[1:4]) for a,b in zip(x,y));assert max_lio<=.01
 max_rotation=max(2*math.acos(min(1.,abs(sum(v*w for v,w in zip(a[4:],b[4:])))/(math.sqrt(sum(v*v for v in a[4:]))*math.sqrt(sum(w*w for w in b[4:]))))) for a,b in zip(x,y));assert max_rotation<=.01

 assert all(r['paired_accuracy'][k]['n']==s['paired_accuracy'][k]['n'] for k in ('lio','hf'))
 outq=dict(stage='P3-Q2',same_cdr=True,same_runtime=True,same_lio_epochs=True,lio_sha_equal=sha(lp)==sha(lq),lio_max_translation_difference_m=max_lio,lio_max_rotation_difference_rad=max_rotation,arms={r['policy']:r,s['policy']:s},single_run_per_arm=True,causal_policy_promoted=False,production_gate=False,causality_claim=False)
 Path(out).write_text(json.dumps(outq,indent=2,allow_nan=False)+'\n')
 print('A/B integrity pass; compare correction, GNSS decisions and accuracy; not promotion')
if __name__=='__main__':main(*sys.argv[1:])
