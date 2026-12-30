"""Known-one-time-seed diagnostic, frozen K12-MS-guard and independent map arms.
No query truth trajectory, no update of fixed T_map_lio, no HF graph claims."""
import collections,csv,json,sys,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
H=Path(__file__).resolve().parent; U=H.parent
sys.path.insert(0,str(U/'map4b'))
from audit import read,write,lines,pose,sha
H=Path(__file__).resolve().parent; U=H.parent
sys.path.insert(0,str(U/'map2e'))
from guard import GuardModels,solve_guard
from geometry import g,support
sys.path.insert(0,str(U/'p3ar1'))
import receipt
def binding(native,seed):
    r=read(native/'receipt.json')
    assert seed['source']=='one reference-derived known seed at first qualified cloud after 4s'
    assert seed['frame']=='map' and seed['base_frame']=='livox_frame'
    # Seed corresponds to original acquisition header, not scan-end. A past
    # high-rate pose must have arrived by that original bag schedule.
    t=int(seed['stamp_ns']);deadline=r['schedule_mono_ns']+int(seed['bag_ns'])-r['first_bag_ns']
    available=[x for x in lines(native/'imu-odom.jsonl') if x['stamp_ns']<=t and x['recv_mono_ns']<=deadline]
    assert available
    x=available[-1];assert 0<=t-x['stamp_ns']<=100_000_000
    L=pose(x['pose'])
    E=np.eye(4);E[:3,3]=[-.011,-.02329,.04412] # frozen native T_imu_lidar, nominal only
    M=pose(seed['pose_xyzw'])@np.linalg.inv(E)
    A=M@np.linalg.inv(L)
    assert np.max(abs(A@L-M))<1e-9
    return A,dict(seed_ns=t,seed_bag_ns=seed['bag_ns'],seed_pose_source_ns=x['stamp_ns'],seed_pose_receive_ns=x['recv_mono_ns'],
        seed_available_mono_ns=deadline,seed_age_ns=t-x['stamp_ns'],T_map_lio=A.tolist(),T_imu_lidar_nominal=E.tolist(),
        seed_reference_derived=True,fixed_after_one_seed=True,no_query_trajectory_fit=True,physical_frame_not_certified=True)
def main(ds,case,native,inputs,out):
    out.mkdir(parents=True,exist_ok=True)
    assert set(p.name for p in inputs.iterdir())=={'seed.json','catalog-manifest.json','intake-report.json','selected.pcd'}
    report=read(native/'A2-report.json'); assert report['stage']=='Map-4-A2-R1' and report['dataset']==ds and report['native_source_qualified_for_diagnostic_match'] and not report['hf_factor_admission']
    cat=read(inputs/'catalog-manifest.json');assert sha(inputs/'seed.json')==cat['seed_sha256']
    seed=read(inputs/'seed.json');assert seed['dataset']==ds
    A,anchor=binding(native,seed);write(out/'fixed-binding.json',anchor)
    geom=read(inputs/'intake-report.json')['geometry'];assert geom['map_sha256']==cat['map_sha256']
    mpath=inputs/'selected.pcd'
    wanted=geom['map_sha256'] if case=='full' else geom['retained'][case]['map_sha256']
    assert sha(mpath)==wanted
    # Model construction and matching both unchanged from Map-3. No query
    # based normal thresholds or calibration; each arm gets exactly one map.
    begin=time.monotonic();models=GuardModels(mpath);ms=models.stats()
    expect=geom['full']['model'] if case=='full' else geom['retained'][case]['model']
    assert ms['selected_map_model']==expect,(ms,expect)
    model_sec=time.monotonic()-begin;rows=[];counts=collections.Counter();attempt=0
    for rec in read(native/'roster.json'):
        status=rec['reason'];t=rec['stamp_ns']
        result=dict(bin=rec['bin'],stamp_ns=t,input_reason=status,attempted=False)
        if t<=anchor['seed_ns'] or rec.get('available_mono_ns',0)<anchor['seed_available_mono_ns']:
            status='before_seed' if t<=anchor['seed_ns'] else ('unqualified_source' if status!='qualified' else 'before_seed_available')
        elif status!='qualified':status='unqualified_source'
        else:
            fp=native/'pose_centered_scans'/rec['centered_xyz_file'];assert sha(fp)==rec['centered_xyz_sha256'] and rec['state_epoch_preserved']
            x=np.fromfile(fp,dtype='<f4').reshape(-1,3).astype(float);assert len(x)==rec['points']
            S=A@pose(rec['pose_xyzw']);d=g.ds(x)
            # Diagnostic only: original seed overlap and geometry support; solver unchanged.
            seed_support={'K12':support(models.base,d,S),'MS12-6':support(models.model,d,S)}
            b=time.monotonic_ns();T,stats=solve_guard(models,x,S);attempt+=1
            result.update(attempted=True,seed_T_map_imu=S.tolist(),seed_support=seed_support,geometry=stats,compute_ms=(time.monotonic_ns()-b)/1e6,
                source_available_mono_ns=rec['available_mono_ns'],T_map_imu=None if T is None else T.tolist(),
                original_seq=rec['original_seq'],imu_xyz_sha256=rec['centered_xyz_sha256'],geometry_frame=rec['frame'],raw_filtered_end_ns=rec['raw_filtered_end_ns'])
            status=stats['reason'];assert (T is None)==(status!='accepted')
        result['status']=status;counts[status]+=1;rows.append(result)
    with (out/'matching.jsonl').open('w') as f:
        for row in rows:f.write(json.dumps(row,allow_nan=False)+'\n')
    accepted=[x['stamp_ns'] for x in rows if x['status']=='accepted']
    after=[x for x in rows if x['stamp_ns']>anchor['seed_ns']]
    times=[x['compute_ms'] for x in rows if x['attempted']]
    seed_stats={k:{'near_fraction_p05_p50_p95':np.quantile([x['seed_support'][k]['near_fraction'] for x in rows if x['attempted']],[.05,.5,.95]).tolist(),
        'planar_fraction_p05_p50_p95':np.quantile([x['seed_support'][k]['plane_fraction'] for x in rows if x['attempted']],[.05,.5,.95]).tolist(),
        'full_rank_count':sum(x['seed_support'][k]['full_rank'] for x in rows if x['attempted'])} for k in ('K12','MS12-6')} if attempt else {}
    z=dict(stage='Map-4-A3-R1',dataset=ds,map_case=case,map_sha256=wanted,model=ms,model_build_s=model_sec,
        roster_sha256=sha(native/'roster.json'),anchor=anchor,scheduled_postseed_bins=len(after),attempted=attempt,
        accepted=len(accepted),accepted_fraction_of_attempts=len(accepted)/attempt if attempt else None,
        disposition=dict(counts),seed_geometry_diagnostic=seed_stats,accepted_first_ns=accepted[0] if accepted else None,accepted_last_ns=accepted[-1] if accepted else None,
        longest_between_accepted_s=max(np.diff(accepted))/1e9 if len(accepted)>1 else None,
        accepted_fraction_of_postseed_bins=len(accepted)/len(after) if after else None,
        postseed_outage_edge_inclusive_max_s=float(max(np.diff([anchor['seed_ns'],*accepted,after[-1]['stamp_ns']]))/1e9) if after else None,
        processing_ms_p50_p95_max=np.quantile(times,[.5,.95,1]).tolist() if times else None,
        offline_diagnostic=True,compute_not_online_latency=True,seed_is_reference_derived=True,source_geometry='pose-centered native world cloud, not certified IMU-frame',hf_factor_admission=False,
        no_per_frame_reference_read=True,query_accuracy_not_measured=True,gnss=False,hf_replay=False,promotion=False)
    # numpy scalar normalization for json
    if z['longest_between_accepted_s'] is not None:z['longest_between_accepted_s']=float(z['longest_between_accepted_s'])
    write(out/'report.json',z);print(z,flush=True)
if __name__=='__main__':main(sys.argv[1],sys.argv[2],*map(Path,sys.argv[3:]))

