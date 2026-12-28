"""Exact Q2 launcher repair: inject into the unique P2-C profile block."""
import hashlib,json,os,difflib
from pathlib import Path

PARENT='6dce829270858de7fa97d5cb86df7dfdc963f1ab5d2c143aac40322aece01c3d'
ANCHOR="aparams.update(gnss_gate_profile='i2nav_1hz_legacy',gnss_rate_hz=1.)\nparam_path.write_text(yaml.safe_dump(params))"
def patch(s,pol):
    assert pol in ('legacy_trace','causal_report_history')
    assert hashlib.sha256(s.encode()).hexdigest()==PARENT
    assert s.count(ANCHOR)==1 and s.count('param_path.write_text(yaml.safe_dump(params))')==2
    assert 'gnss_covariance_policy' not in s
    b=ANCHOR.replace('param_path.write_text', "assert 'gnss_covariance_policy' not in aparams\naparams['gnss_covariance_policy']="+repr(pol)+"\nparam_path.write_text")
    n=s.replace(ANCHOR,b,1)
    assert n.replace(b,ANCHOR,1)==s
    compile(n,'q2r1','exec')
    return n
def main():
    p=Path('runner-generated/replay_paused.py');s=p.read_text();pol=os.environ['Q2_POLICY']
    n=patch(s,pol);p.write_text(n)
    e=Path('evidence/candidate-build')
    (e/'q2-policy-receipt.json').write_text(json.dumps(dict(policy=pol,before=PARENT,after=hashlib.sha256(n.encode()).hexdigest(),only_delta='adapter.gnss_covariance_policy',factor_delay_s=0,reference_isolated=True,promotion=False,reversible=True,prior_generic_anchor_occurrences=2),indent=2)+'\n')
    (e/'q2r1-launcher.patch').write_text(''.join(difflib.unified_diff(s.splitlines(True),n.splitlines(True),fromfile='paused.original',tofile='paused.q2r1')))
if __name__=='__main__':main()
