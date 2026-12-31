"""Join prior reference-isolated oracle summaries with current real-seed geometry by epoch.
The old causal error is from a different historical seed policy: not current truth error.
No pose or reference trajectory reaches live/shadow matching."""
import collections as C,sys
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4o'))
from normal_model import read,write
from radius_eval import lines
def main(rank,oracle,full,out):
    q=read(rank/'report.json');assert q['stage']=='Map-4P-D04-rank-decomposition' and not q['hf_admission']
    R=lines(rank/'rows.jsonl');assert len(R)==676
    O=read(oracle/'report.json');F=read(full/'report.json')
    assert O['stage']==F['stage']=='Map-4-B4-native-oracle' and O['dataset']==F['dataset']=='D04' and O['map_case']=='normal-priority-52' and F['map_case']=='full'
    def join(root):
        a=lines(root/'rows.jsonl');z={x['stamp_ns']:x for x in a};assert len(z)==len(a)==678;return z
    a,b=join(oracle),join(full);assert set(a)==set(b)
    G={}
    for reason in sorted(set(x['baseline_reason'] for x in R)):
        x=[r for r in R if r['baseline_reason']==reason];common=[r for r in x if r['source_ns'] in a]
        y=[r for r in common if a[r['source_ns']]['reference_qualified'] and b[r['source_ns']]['reference_qualified']]
        assert all(r['points']==a[r['source_ns']]['oracle_seed_support']['points']==b[r['source_ns']]['oracle_seed_support']['points'] for r in y)
        def kval(r,d):return d[r['source_ns']]['oracle_seed_support']['near_fraction']
        def acc(r,d):return d[r['source_ns']]['oracle_status']=='accepted'
        def med(v):return float(np.median(v)) if v else None
        G[reason]=dict(count=len(x),same_epoch_count=len(common),both_reference_qualified=len(y),
           current_seed_near_median=med([r['near_fraction'] for r in y]),
           oracle_52_near_median=med([kval(r,a) for r in y]),oracle_full_near_median=med([kval(r,b) for r in y]),
           oracle_52_accepted=sum(acc(r,a) for r in y),oracle_full_accepted=sum(acc(r,b) for r in y),
           oracle_52_recovered_current_reject=sum(acc(r,a) for r in y if reason!='accepted'),
           oracle_52_or_full_only=dict(C.Counter(f"{a[r['source_ns']]['oracle_status']}->{b[r['source_ns']]['oracle_status']}" for r in y)),
           historical_causal_seed_to_nominal_reference_median_m=med([a[r['source_ns']]['causal_seed_to_nominal_reference']['m'] for r in y]))
    report=dict(stage='Map-4P-D04-isolated-oracle-join',groups=G,same_epoch_only=True,
        historical_seed_error_not_current_seed_error=True,reference_frame_not_formally_certified=True,
        archive_nominal_reference_diagnostic_only=True,reference_never_passed_to_runtime=True,formal_accuracy=False,hf_admission=False,promotion=False)
    out.mkdir(parents=True,exist_ok=True);write(out/'report.json',report);print(report)
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
