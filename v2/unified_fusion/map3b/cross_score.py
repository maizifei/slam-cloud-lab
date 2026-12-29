"""Post-run sparse exact-epoch diagnostic; reference never enters matcher job."""
import csv,json,sys,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'p3ar1'))
import receipt
MODELS=('seed_pose','K12-MS-guard','MS-radius-1.3-shadow')
def metric(v,den):
    if not v:return dict(matched=0,missing=den,xyz_rmse_m=None,angle_rmse_deg=None,correct=0,danger=0)
    p=np.array([x[0] for x in v]);a=np.array([x[1] for x in v])
    return dict(matched=len(v),missing=den-len(v),xyz_rmse_m=float(np.sqrt(np.mean(p*p))),
        angle_rmse_deg=float(np.sqrt(np.mean(a*a))),xyz_p95_m=float(np.quantile(p,.95)),
        correct=int(np.sum((p<=.2)&(a<=5))),danger=int(np.sum((p>1.)|(a>15.))))
def run(ds,geometry,evaluator,rawscore,out):
    lock=receipt.read(U/'map2e/CROSS_LOCK.json')[ds]
    m=receipt.read(evaluator/'manifest.json');r=receipt.read(geometry/'report.json');rows=receipt.read(geometry/'rows.json')
    assert receipt.sha(evaluator/'manifest.json')==r['source_manifest_sha256']==lock['manifest_sha256'] and m==lock['manifest']
    assert r['dataset']==ds and r['map_sha256']==m['map_sha256'] and r['approximate_past_twist'] and r['source_seed_unchanged'] and not r['query_truth_read'] and not r['formal_accuracy']
    assert receipt.sha(evaluator/'reference.csv')==m['reference_sha256'] and receipt.sha(evaluator/'clouds.csv')==m['clouds_sha256']
    with (evaluator/'reference.csv').open() as f:ref={int(x['stamp_ns']):x for x in csv.DictReader(f)}
    with (evaluator/'clouds.csv').open() as f:clouds={int(x['stamp_ns']):int(x['bag_ns']) for x in csv.DictReader(f)}
    assert len(ref)==m['reference_rows'] and len(clouds)==m['counts'][m['s1_cloud_topic']]
    assert len(rows)==r['sampled'] and len({x['stamp_ns'] for x in rows})==len(rows)
    stamps=[];nxt=r['seed_stamp_ns']+1_000_000_000
    for t in sorted(clouds):
        if t>=nxt:stamps.append(t);nxt=t+1_000_000_000
    assert [x['stamp_ns'] for x in rows]==stamps and all(clouds[x['stamp_ns']]==x['bag_ns'] for x in rows)
    values={k:{} for k in MODELS};missing_ref=sum(t not in ref for t in stamps);den=len(stamps)-missing_ref
    for x in rows:
        t=x['stamp_ns']
        if t not in ref:continue
        z=ref[t];p=np.array([float(z[a]) for a in ('x','y','z')]);R=Rotation.from_quat([float(z[a]) for a in ('qx','qy','qz','qw')])
        for k in MODELS:
            v=x['seed_pose'] if k=='seed_pose' else x['methods'][k]['pose']
            if v is None:continue
            T=np.array(v);d=float(np.linalg.norm(T[:3,3]-p));a=float(np.degrees((R.inv()*Rotation.from_matrix(T[:3,:3])).magnitude()))
            values[k][t]=(d,a)
    summary={k:metric(list(v.values()),den) for k,v in values.items()}
    # Matched-only RMSE has unequal denominators; compare on common epochs too.
    common={}
    for k in MODELS[1:]:
        for b in ('seed_pose','K12-MS-guard'):
            ts=sorted(set(values[k])&set(values[b]))
            common[k+'__vs__'+b]=dict(n=len(ts),candidate=metric([values[k][t] for t in ts],len(ts)),baseline=metric([values[b][t] for t in ts],len(ts)))
    old=receipt.read(rawscore/'report.json');assert old['dataset']==ds and old['approximate_past_twist'] and old['all_source_epochs']==len(stamps) and old['exact_reference_epochs']==den
    for key in MODELS[:2]:
        assert old['summary'][key]['matched']==summary[key]['matched'] and old['summary'][key]['correct']==summary[key]['correct']
        for metric_name in ('xyz_rmse_m','angle_rmse_deg'):
            a,b=old['summary'][key][metric_name],summary[key][metric_name];assert (a is None and b is None) or (a is not None and b is not None and abs(a-b)<1e-6)
    out.mkdir(parents=True,exist_ok=True)
    result=dict(stage='Map-2-C2-D-R2-normal-radius-shadow-score',dataset=ds,all_source_epochs=len(stamps),exact_reference_epochs=den,
        no_reference_epochs=missing_ref,summary=summary,prior_causal_twist_summary=old['summary'],paired_common=common,geometry=r['summary'],
        reference_frame_hypothesis=m['reference_pose_frame_hypothesis'],diagnostic_thresholds=dict(correct_m=.2,correct_deg=5,danger_m=1.,danger_deg=15),
        seed_reference_derived_once=True,raw_header_rigid=False,approximate_past_twist=True,twist_applied=r['twist_applied'],
        seed_support={mode:{k:{metric:float((np.mean if metric=='full_rank' else np.median)([x['seed_support'][mode][k][metric] for x in rows])) for metric in ('near_fraction','plane_fraction','full_rank')} for k in ('K12','MS12-6','MS-radius-1.3-shadow')} for mode in ('rigid','causal_twist')},formal_accuracy=False,promotion=False,query_alignment=False,rank_recovery_is_diagnostic_only=True,
        model_diagnostics=r['model']['extended_map_normals'],new_shadow_accepted=r['new_shadow_accepted'],wrong_seed_probe_count=r['wrong_seed_probe_count'],wrong_seed_adaptive_accepted=r['wrong_seed_adaptive_accepted'],
        new_shadow_small_probes=[row['new_shadow_small_probes'] for row in rows if 'new_shadow_small_probes' in row])
    receipt.write(out/'report.json',result);print(json.dumps(result,indent=2),flush=True)
if __name__=='__main__':run(sys.argv[1],*map(Path,sys.argv[2:]))


