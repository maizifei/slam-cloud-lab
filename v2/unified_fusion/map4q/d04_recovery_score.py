"""Post-search-only nominal reference and ambiguity audit. No reference file
is available in any search runner. Shadow poses cannot enter live HF.
"""
import sys,collections as C,json
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(U/'map4e'))
from common import reference,E,delta
sys.path.insert(0,str(U/'map4o'))
from normal_model import read,write,sha
def main(root,ev,out):
    reports=[read(root/str(i)/'report.json') for i in range(4)];ro=reports[0]['full_probe_roster']
    assert all(r['stage']=='Map-4Q-D04-bounded-recovery-shadow' and r['full_probe_roster']==ro and r['shards']==4 and r['shard']==i and r['reference_absent'] and not r['runtime_admission'] for i,r in enumerate(reports))
    rows=[]
    for i,r in enumerate(reports):
        q=read(root/str(i)/'rows.json');assert len(q)==r['count']==len(ro[i::4])
        assert [(v['index'],v['source_ns'],v['kind']) for v in q]==[(v['index'],v['source_ns'],v['kind']) for v in ro[i::4]];rows+=q
    rows.sort(key=lambda v:v['index']);assert len(rows)==len(ro)
    ref=reference(ev,'D04');R=[]
    for v in rows:
        P,g=ref.at(v['source_ns'],150_000_000);x=dict(index=v['index'],source_ns=v['source_ns'],kind=v['kind'],disposition=v['disposition'],qualified=v['qualified'],reference_qualified=P is not None)
        if v['qualified']:
            assert v['distinct_validated_clusters']==1
            if P is not None:
                T=np.asarray(v['shadow_T_map_imu']);x['nominal_errors']={'reference_as_lidar':delta(T,P@np.linalg.inv(E())),'reference_as_imu':delta(T,P)}
                x['nominal_small_error_both']=all(y['m']<=.5 and y['deg']<=5 for y in x['nominal_errors'].values())
            if v['kind']=='healthy_synthetic':x['historical_map_pose_delta_m']=v['delta_to_historical_map_pose_m'];x['historical_map_pose_delta_deg']=v['delta_to_historical_map_pose_deg']
        R.append(x)
    G={}
    for kind in ('healthy_synthetic','natural_loss'):
        a=[v for v in R if v['kind']==kind];p=[v for v in a if v['qualified']];b=[v for v in p if v['reference_qualified']]
        G[kind]=dict(count=len(a),dispositions=dict(C.Counter(v['disposition'] for v in a)),shadow_unique=len(p),
           reference_qualified=sum(v['reference_qualified'] for v in a),unique_and_reference_qualified=len(b),nominal_small_error_both=sum(v['nominal_small_error_both'] for v in b),
           nominal_error_not_small=sum(not v['nominal_small_error_both'] for v in b),unscored_unique=sum(not v['reference_qualified'] for v in p))
    out.mkdir(parents=True,exist_ok=True);write(out/'rows.json',R)
    report=dict(stage='Map-4Q-D04-bounded-shadow-post-score',groups=G,reference_only_after_search=True,reference_frame_uncertified=True,
      nominal_threshold_m=.5,nominal_threshold_deg=5,not_a_calibrated_acceptance_gate=True,not_global_relocalization=True,
      no_pose_export=True,runtime_admission=False,formal_accuracy=False,promotion=False)
    write(out/'report.json',report);print(json.dumps(report,indent=2))
if __name__=='__main__':main(*map(Path,sys.argv[1:]))
