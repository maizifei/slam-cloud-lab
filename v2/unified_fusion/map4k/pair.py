"""Compare live producer arm to archived strict Map-4G H control.
No evaluator is mounted until replay is complete. A failed pair gate still leaves
all graph/producer evidence intact and is not silently admitted as accuracy."""
import sys,csv,json
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4g'))
import pair_score as ps
from pair_score import read,write,sha
def main(ds,arm,h,m,b2,ev,out):
    out.mkdir(parents=True,exist_ok=True);a=h/'arm';b=m/'arm';ra=read(a/'G-report.json');rb=read(b/'G-report.json')
    assert ra['stage']=='Map-4G-graph-H' and rb['stage']=='Map-4K-live' and rb['integrity_pass']
    assert ra['dataset']==rb['dataset']==ds and rb['arm']==arm
    qa=read(a/'input.json');qb=read(b/'bag-input.json')
    exact=dict(common_CDR_delivery=all(qa[k]==qb[k] for k in qa),
        shared_manifest=sha(a/'shared-manifest.json')==sha(b/'shared-manifest.json'),
        common_receipt=read(a/'common-input.json')==read(b/'common-input.json'),
        core_and_source=all(sha(a/k)==sha(b/k) for k in ('core.yaml','lio-roster.json','source-plan.json')),
        runtime=all(read(h/f'runtime-{stage}/runtime-binaries.json')==read(m/f'runtime-{stage}/runtime-binaries.json') for stage in ('before','after')),
        IMU_callbacks=sha(a/'run/imu_received_ns.txt')==sha(b/'run/imu_received_ns.txt'),
        LIO_callbacks_and_poses=sha(a/'run/lio_local.tum')==sha(b/'run/lio_local.tum'),
        LIO_factor_count=ra['actual_graph_factors']['LioAbsolute']==rb['lio_factors'])
    A=ps.tape(h);B=ps.tape(m);total=ps.intervals(A,B)
    epochs=ps.map_epochs(m) if rb['map_factors'] else []
    assert len(epochs)==rb['map_factors'] and epochs==sorted(set(epochs)) and rb['gnss_factors']==0
    r=dict(stage='Map-4K-paired',dataset=ds,arm=arm,checks=exact,pair_pass=all(exact.values()) and total['comparison_n']>.9*len(B.t),
        exact_common_CDR_and_delivery=exact['common_CDR_delivery'],map_factors=len(epochs),map_sent=rb['producer_published'],
        H_lio_factors=ra['actual_graph_factors']['LioAbsolute'],M_lio_factors=rb['lio_factors'],pair_delta=total,
        H_output_gap_s=ra['hf_max_output_gap_s'],M_output_gap_s=rb['hf_max_output_gap_s'],
        first_map_factor_ns=epochs[0] if epochs else None,last_map_factor_ns=epochs[-1] if epochs else None,
        after_last_map_factor_s=float((B.t[-1]-epochs[-1])/1e9) if epochs else None,formal_accuracy=False,promotion=False)
    write(out/'paired-report.json',r);print(r,flush=True)
    if not r['pair_pass']:raise RuntimeError('Exact paired admission failed; no reference scoring')
    if not epochs:
        write(out/'report.json',dict(stage='Map-4K-no-map',dataset=ds,arm=arm,nominal_score_skipped=True,reason='no actual map factor',formal_accuracy=False,promotion=False));return
    # Existing scorer uses the same all-attempted B2 epoch roster, locked
    # evaluator and one-seed transform, but actual live graph factor epochs.
    ps.score(ds,arm,h,m,b2,ev,out,out)
    z=read(out/'report.json');z.update(stage='Map-4K-live-nominal-score',actual_live_producer=True,feedback_mode=rb['feedback_mode'],feedback_audit=rb['feedback_audit'],schedule_audit=rb['schedule_audit']);write(out/'report.json',z)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))



