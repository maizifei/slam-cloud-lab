"""Actual map-space retention with identical original input and HF binary.
The cropped PCD is the ONLY map used by the online registration KD trees.
"""
import collections as C,csv,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from spatial_geometry import prepare as crop,verify,tile_rows,tile_class,CASES
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map2f'))
import joint as j
p=j.p;POLICY='K12-MS-guard'
LOCK=p.read(H/'SPATIAL_PLAN.json')
def check_lock(r,case):
    assert r==LOCK[case], 'spatial plan differs from preflight on immutable map';return r
def prepare(o,prior,case):
    check_lock(crop(o,case,j.g.LOCK['map_sha256']),case)
    j.prepare(o,prior)
def replay(o,case):
    check_lock(verify(o,j.g.LOCK['map_sha256'],case),case)
    assert not (o/'map-availability.json').exists()
    j.replay(o,POLICY)
def audit(o,case,baseline):
    r=check_lock(verify(o,j.g.LOCK['map_sha256'],case),case)
    j.audit(o,POLICY)
    post_audit(o,case,baseline,r)
def post_audit(o,case,baseline,r):
    z=p.read(o/'JOINT-report.json');m=p.read(o/'map-model.json')
    assert m['policy']==POLICY and m['selected_map_model']['points']==r['retained_points']
    # Source scans and causal seed are exactly the original tape, independent of crop.
    old={x['source_ns']:x for x in map(json.loads,(baseline/'arm/run/producer.jsonl').open())}
    new={x['source_ns']:x for x in map(json.loads,(o/'run/producer.jsonl').open())}
    assert len(old)==len(new)==562 and set(old)==set(new)
    assert all(x['reason']!='map_unavailable' for x in new.values())
    pairs=[];seed_classes=C.defaultdict(C.Counter);unknown=0
    retained={(x['ix'],x['iy']) for x in r['inventory'] if x['retained']}
    for t,x in new.items():
        y=old[t]
        if 'source_scan_sha256' in x and 'source_scan_sha256' in y:assert x['source_scan_sha256']==y['source_scan_sha256']
        if 'seed_T_map_imu' not in x:unknown+=1;continue
        T=np.array(x['seed_T_map_imu'])
        if 'seed_T_map_imu' in y:assert np.max(abs(T-np.array(y['seed_T_map_imu'])))<1e-10
        ij=tuple(tile_rows(T[:3,3].reshape(1,3))[0])
        key='retained_occupied_tile' if ij in retained else 'omitted_or_empty_tile'
        seed_classes[key][x['reason']]+=1
        if x['reason']=='published' and y['reason']=='published':
            a,b=np.array(x['T_map_imu']),np.array(y['T_map_imu'])
            pairs.append([float(np.linalg.norm(a[:3,3]-b[:3,3])),float(np.degrees(Rotation.from_matrix(b[:3,:3].T@a[:3,:3]).magnitude()))])
    def metric(v):
        return dict(n=len(v),rms=float(np.sqrt(np.mean(np.square(v)))),p95=float(np.quantile(v,.95)),max=float(max(v))) if len(v) else None
    with (o/'run/map_prior_decisions.csv').open() as f:accepted=[float(x['epoch']) for x in csv.DictReader(f) if x['event']=='submit']
    assert len(accepted)==z['actual_graph_factors']['MapAbsolute'] and accepted==sorted(set(accepted))
    a=j.P['approval_ns']/1e9;b=j.P['end_imu_ns']/1e9
    stream=[a]+[t for t in accepted if a<=t<=b]+[b];dt=np.diff(stream);i=int(np.argmax(dt))
    # This is a measurement-free interval length, not pose error.
    diag=dict(matching_model=m,seed_tile_reason_counts={k:dict(v) for k,v in seed_classes.items()},seed_missing_due_to_callback_or_deadline=unknown,
        common_published_count=len(pairs),common_published_position_difference_m=metric([x[0] for x in pairs]),
        common_published_rotation_difference_deg=metric([x[1] for x in pairs]),
        lost_original_publications=sum(old[t]['reason']=='published' and new[t]['reason']!='published' for t in new),
        new_publications=sum(old[t]['reason']!='published' and new[t]['reason']=='published' for t in new),
        longest_no_map_factor_s=float(dt[i]),longest_no_map_factor_start_s=stream[i],longest_no_map_factor_end_s=stream[i+1],
        continuous_truth=False,comparison_is_not_accuracy=True)
    z.update(stage='Map-3-C1',spatial_map=r,spatial_retention_verified=True,spatial_diagnostic=diag,
        matcher_loaded_retained_map_only=True,all_source_scans_verified=True,original_frozen_anchor=True,
        temporal_mask=False,formal_accuracy_admission=False,promotion=False)
    p.write(o/'JOINT-report.json',z);print(json.dumps(z,indent=2),flush=True)
if __name__=='__main__':
    mode=sys.argv[1];o=Path(sys.argv[2])
    if mode=='prepare':prepare(o,Path(sys.argv[3]),sys.argv[4])
    elif mode=='replay':replay(o,sys.argv[3])
    else:assert mode=='audit';audit(o,sys.argv[3],Path(sys.argv[4]))
