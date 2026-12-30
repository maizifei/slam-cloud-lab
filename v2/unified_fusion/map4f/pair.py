"""Strict same-tape H/M comparison; no reference. Differences are not accuracy."""
import sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4e'))
from common import read,write,sha,stats,Tape,pose,delta
def main(h,m,out):
    a=h/'arm';b=m/'arm';ra=read(a/'M0-report.json');rb=read(b/'M0-report.json')
    assert ra['stage']=='Map-4-M0-H' and rb['stage']=='Map-4-M0-M' and rb['map_factors']>0 and rb['gnss_factors']==0
    assert read(a/'common-input.json')==read(b/'common-input.json')
    assert read(a/'map-plan.json')==read(b/'map-plan.json') and sha(a/'core.yaml')==sha(b/'core.yaml')
    for stage in ('before','after'):assert read(h/f'runtime-{stage}/runtime-binaries.json')==read(m/f'runtime-{stage}/runtime-binaries.json')
    A=np.loadtxt(a/'run/hf_local.tum');B=np.loadtxt(b/'run/hf_local.tum');T=Tape(np.rint(A[:,0]*1e9).astype(np.int64),A[:,1:]);diff=[]
    for x in B:
        t=round(float(x[0])*1e9);P,_=T.at(t,75_000_000)
        if P is not None:diff.append(delta(P,pose(x[1:])))
    assert len(diff)>.9*len(B)
    out.mkdir(parents=True,exist_ok=True)
    r=dict(stage='Map-4-M0-paired',exact_imu_lio_CDR_and_delivery=True,exact_core_and_adapter=True,
        map_absolute_buffered=rb['map_factors'],gnss_off=True,hf_H_samples=len(A),hf_M_samples=len(B),
        H_output_gap_s=ra['hf_max_output_gap_s'],M_output_gap_s=rb['hf_max_output_gap_s'],
        common_epoch_comparison_count=len(diff),M_minus_H_position_m=stats([x['m'] for x in diff]),M_minus_H_rotation_deg=stats([x['deg'] for x in diff]),
        no_reference=True,trajectory_difference_not_accuracy_or_causal_proof=True,formal_accuracy=False,promotion=False)
    write(out/'paired-report.json',r);print(r,flush=True)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
