"""Verify original Map-4M pair from archived actual H/M logs, retain density failure."""
import json,sys
from pathlib import Path
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4m'))
from mechanism import pair,read,write
def main(h,m,old_pair,closeout,failed,out):
    out.mkdir(parents=True,exist_ok=True);r=pair(h,m,out/'actual')
    a=read(old_pair/'report.json');assert r==a and r['H_strict_gate'] and r['M_strict_gate'] and r['identical_buffered_LIO_source_epochs']
    assert r['H_lio_buffered']==r['M_lio_buffered']==8212 and r['map_factors']==273
    x=read(closeout/'closeout.json');v=x['warmup_pair'];assert v['map_factors']==192 and not v['H_strict_gate'] and not v['M_strict_gate']
    assert (failed/'density.log').stat().st_size==0
    z=dict(stage='Map-4N-Map4M-closeout',full_pair=r,warmup_pair=v,old_density_workflow_failed_before_map_build=True,
        original_failure_preserved=True,full_input_strict_gate_pass=True,warmup_policy_not_promoted=True,
        coverage_screen_pass=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',z);print(json.dumps(z,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
