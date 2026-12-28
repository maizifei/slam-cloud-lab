"""One explicit config intervention, not a change to R4 or the frozen request."""
import json,os,hashlib
from pathlib import Path
p=Path('runner-generated/replay_paused.py');s=p.read_text();pol=os.environ['Q2_POLICY']
assert pol in ('legacy_trace','causal_report_history')
a="param_path.write_text(yaml.safe_dump(params))"
b="aparams['gnss_covariance_policy']="+repr(pol)+"\n"+a
assert s.count(a)==1 and 'gnss_covariance_policy' not in s
n=s.replace(a,b,1);assert n.replace(b,a,1)==s;compile(n,'q2','exec')
p.write_text(n)
Path('evidence/candidate-build/q2-policy-receipt.json').write_text(json.dumps(dict(policy=pol,before=hashlib.sha256(s.encode()).hexdigest(),after=hashlib.sha256(n.encode()).hexdigest(),only_delta='adapter.gnss_covariance_policy',factor_delay_s=0,reference_isolated=True,promotion=False),indent=2)+'\n')
