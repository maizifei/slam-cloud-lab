"""B4 isolated nominal-reference initialization diagnostic on direct native scans.
Oracle results are never eligible observations and never exported as runtime tape.
"""
import collections,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4e'))
from common import read,write,sha,reference,E,stats,delta
sys.path.insert(0,str(U/'map4c'))
from match import GuardModels,solve_guard,g,support
def main(ds,case,native,b2,mappath,ev,out):
    out.mkdir(parents=True,exist_ok=True);r=read(b2/'report.json')
    assert r['stage']=='Map-4-B2' and r['dataset']==ds and r['map_case']==case and sha(mappath)==r['map_sha256']
    assert r['source_roster_sha256']==sha(native/'native-body-roster.json')
    assert np.allclose(E(),np.array(r['anchor']['T_imu_lidar_nominal']),atol=0,rtol=0)
    ref=reference(ev,ds);model=GuardModels(mappath);assert model.stats()==r['model']
    rows=[];seed_ns=r['anchor']['seed_ns']
    for x in map(json.loads,(b2/'rows.jsonl').open()):
        if not x['attempted']:continue
        t=x['stamp_ns'];R,bracket=ref.at(t,150_000_000)
        z=dict(stamp_ns=t,offset_s=(t-seed_ns)/1e9,causal_status=x['causal']['status'],reference_qualified=R is not None)
        if R is None:rows.append(z);continue
        T=R@np.linalg.inv(E());C=np.array(x['causal']['seed_T_map_imu']);fp=native/'native_trace'/f"body-{x['index']}.xyz"
        assert sha(fp)==x['body_sha256'];pts=np.fromfile(fp,dtype='<f4').reshape(-1,3).astype(float);assert len(pts)>0 and np.isfinite(pts).all()
        d=g.ds(pts);Y,v=solve_guard(model,pts,T)
        z.update(reference_bracket_ns=bracket,causal_seed_to_nominal_reference=delta(C,T),
            causal_seed_support=support(model.model,d,C),oracle_seed_support=support(model.model,d,T),
            oracle_status=v['reason'],oracle_geometry=v,oracle_result_to_nominal_reference=None if Y is None else delta(Y,T))
        rows.append(z)
    groups={}
    for name,rs in [('all',rows),('first_110s',[x for x in rows if x['offset_s']<=110]),('after_110s',[x for x in rows if x['offset_s']>110]),
        ('causal_reject',[x for x in rows if x['causal_status']!='accepted'])]:
        q=[x for x in rs if x['reference_qualified']]
        groups[name]=dict(attempted=len(rs),reference_qualified=len(q),causal_accepted=sum(x['causal_status']=='accepted' for x in q),
            oracle_accepted=sum(x['oracle_status']=='accepted' for x in q),oracle_dispositions=dict(collections.Counter(x['oracle_status'] for x in q)),
            oracle_recovered_causal_reject=sum(x['causal_status']!='accepted' and x['oracle_status']=='accepted' for x in q),
            causal_seed_error_m=stats([x['causal_seed_to_nominal_reference']['m'] for x in q]),
            oracle_near_fraction=stats([x['oracle_seed_support']['near_fraction'] for x in q]),
            causal_near_fraction=stats([x['causal_seed_support']['near_fraction'] for x in q]),
            oracle_plane_fraction=stats([x['oracle_seed_support']['plane_fraction'] for x in q]),
            causal_plane_fraction=stats([x['causal_seed_support']['plane_fraction'] for x in q]))
    z=dict(stage='Map-4-B4-native-oracle',dataset=ds,map_case=case,groups=groups,matched_native_body=True,reference_only_in_isolated_evaluator=True,
        NO_RUNTIME_EXPORT=True,nominal_extrinsic_not_certified=True,no_gate_tuning=True,formal_accuracy=False,promotion=False)
    with (out/'rows.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    write(out/'report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))
