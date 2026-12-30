"""Independent post-match nominal reference scoring, no fitting or feedback."""
import json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H.parent/'map4e'))
from common import read,write,sha,reference,E,delta,stats
def main(ds,case,b2,ev,out):
    r=read(b2/'report.json');assert r['dataset']==ds and r['map_case']==case and r['no_reference_trajectory_access']
    assert read(ev/'manifest.json')['map_sha256']==({'D03':'0934237c00731289ec0102b62ebd200fcd6fa18e7d9fd2811f40ddc107751c1d','D04':'d80854cdcb6c6cf7bbb57fa69e4ced11770bda6a154253b21781d0e757eace08'}[ds])
    ref=reference(ev,ds);rows=[]
    for x in map(json.loads,(b2/'rows.jsonl').open()):
        if not x['attempted']:continue
        T,bracket=ref.at(x['stamp_ns'],150_000_000)
        q=dict(stamp_ns=x['stamp_ns'],reference_qualified=T is not None,tail_fraction=x['tail_fraction'])
        if T is not None:
            M=T@np.linalg.inv(E());q['bracket_ns']=bracket
            for arm in ('fixed','causal'):
                if x[arm]['status']=='accepted':q[arm]=delta(np.array(x[arm]['T_map_imu']),M)
        rows.append(q)
    groups={}
    for arm in ('fixed','causal'):
        for tag,sel in [('all',rows),('tail_le_20pct',[x for x in rows if x['tail_fraction']<=.2])]:
            v=[x[arm] for x in sel if arm in x]
            groups[arm+'_'+tag]=dict(scored=len(v),position_m=stats([x['m'] for x in v]),rotation_deg=stats([x['deg'] for x in v]))
    z=dict(stage='Map-4-B2-S',dataset=ds,map_case=case,match_report_sha256=sha(b2/'report.json'),attempted=len(rows),
        reference_qualified=sum(x['reference_qualified'] for x in rows),groups=groups,nominal_reference_only=True,
        no_reference_fit=True,formal_accuracy=False,covariance_certified=False,promotion=False)
    write(out/'per-epoch.json',rows);write(out/'report.json',z);print(z,flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
