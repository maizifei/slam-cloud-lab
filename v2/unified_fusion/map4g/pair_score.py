"""Exact paired admission, then separate nominal-reference diagnostic.
No evaluator used in preparation or replay. No trajectory fitting."""
import csv,json,sys
from pathlib import Path
import numpy as np
H=Path(__file__).resolve().parent;U=H.parent
sys.path.insert(0,str(U/'map4e'))
from common import read,write,sha,stats,Tape,pose,delta,reference,E
IMU='/livox/imu';LIO='/lio/odom';MAP='/map/prior_pose';ANCHOR='/map/prior_anchor'
def tape(root):
    a=np.loadtxt(root/'arm/run/hf_local.tum');assert a.ndim==2 and a.shape[1]==8
    return Tape(np.rint(a[:,0]*1e9).astype(np.int64),a[:,1:])
def intervals(a,b):
    dif=[]
    for t,v in zip(b.t,b.v):
        P,_=a.at(t,75_000_000)
        if P is not None:dif.append(delta(P,pose(v)))
    return dict(comparison_n=len(dif),target_n=len(b.t),position_m=stats([x['m'] for x in dif]),rotation_deg=stats([x['deg'] for x in dif]))
def map_epochs(root):
    rows=list(csv.DictReader((root/'arm/run/map_prior_decisions.csv').open()))
    plan=read(root/'arm/map-plan.json');sources=[x['source_ns'] for x in plan['map_rows']]
    exact=[]
    for x in rows:
        if x['event']!='submit':continue
        n=round(float(x['epoch'])*1e9);match=[t for t in sources if abs(t-n)<=1000]
        assert len(match)==1;exact.append(match[0])
    return exact
def pair(ds,arm,h,m,out):
    out.mkdir(parents=True,exist_ok=True);a=h/'arm';b=m/'arm';ra=read(a/'G-report.json');rb=read(b/'G-report.json')
    z=read(a/'shared-manifest.json')
    assert z['dataset']==ds and z['raw_imu_lio_forked_without_reserialization'] and z['no_reference_trajectory']
    assert z==read(b/'shared-manifest.json') and sha(a/'shared-manifest.json')==sha(b/'shared-manifest.json')==ra['shared_manifest_sha256']==rb['shared_manifest_sha256']
    assert ra['stage']=='Map-4G-graph-H' and rb['stage']=='Map-4G-graph-'+arm and rb['map_factors']>0 and rb['gnss_factors']==0
    assert sha(b/'map-plan.json')==z['arms'][arm]['plan_sha256']
    qa=read(a/'input.json');qb=read(b/'input.json');assert set(qa)=={IMU,LIO} and set(qb)=={IMU,LIO,MAP,ANCHOR}
    assert all(qa[k]==qb[k] for k in qa)
    assert read(a/'common-input.json')==read(b/'common-input.json')==ra['common_input']==rb['common_input']==z['common']
    assert all(sha(a/k)==sha(b/k) for k in ('core.yaml','lio-roster.json','source-plan.json'))
    for stage in ('before','after'):assert read(h/f'runtime-{stage}/runtime-binaries.json')==read(m/f'runtime-{stage}/runtime-binaries.json')
    # Compare callback epochs exactly; received LIO poses must match (rather
    # than rely on only matching bag input). TUM text is deterministically written.
    assert sha(a/'run/imu_received_ns.txt')==sha(b/'run/imu_received_ns.txt')
    assert sha(a/'run/lio_local.tum')==sha(b/'run/lio_local.tum')
    assert ra['actual_graph_factors']['LioAbsolute']==rb['lio_factors']
    A=tape(h);B=tape(m);total=intervals(A,B);assert total['comparison_n']>.9*len(B.t)
    epochs=map_epochs(m);assert len(epochs)==rb['map_factors'] and epochs==sorted(set(epochs))
    first,last=epochs[0],epochs[-1];q=read(b/'map-plan.json');first_process=min(float(x['process_state']) for x in csv.DictReader((b/'run/map_prior_decisions.csv').open()) if x['event']=='submit')
    before= [delta(A.at(t,75_000_000)[0],pose(v))['m'] for t,v in zip(B.t,B.v) if t<round(first_process*1e9) and A.at(t,75_000_000)[0] is not None]
    r=dict(stage='Map-4G-paired',dataset=ds,arm=arm,exact_common_CDR_and_delivery=True,exact_runtime_and_core=True,
        callback_IMU_epochs_and_LIO_pose_tape_exact=True,common_input=z['common'],map_sent=q['clean_map_count'],map_factors=rb['map_factors'],
        gnss_factors=0,lio_factors=rb['lio_factors'],map_events=rb['map_events'],first_map_factor_ns=first,last_map_factor_ns=last,
        after_last_map_factor_s=float((B.t[-1]-last)/1e9),H_output_gap_s=ra['hf_max_output_gap_s'],M_output_gap_s=rb['hf_max_output_gap_s'],
        H_max_step_m=ra['hf_max_position_step_m'],M_max_step_m=rb['hf_max_position_step_m'],pair_delta=total,
        before_first_factor_processing_position_delta_m=stats(before),no_reference=True,formal_accuracy=False,promotion=False)
    write(out/'paired-report.json',r);print(r,flush=True)
def score(ds,arm,h,m,b2,ev,paired,out):
    out.mkdir(parents=True,exist_ok=True);pr=read(paired/'paired-report.json');assert pr['dataset']==ds and pr['arm']==arm and pr['exact_common_CDR_and_delivery']
    A=tape(h);B=tape(m);ref=reference(ev,ds);rr=read(b2/'report.json');binding=read(b2/'fixed-binding.json');mp=read(m/'arm/map-plan.json');mr=read(m/'arm/G-report.json')
    assert rr['dataset']==ds and rr['map_sha256']==mp['map_sha256'] and sha(b2/'report.json')==mp['source_bootstrap']['anchor_b1_report_sha256']
    assert np.allclose(E(),np.array(binding['T_imu_lidar_nominal']),atol=0,rtol=0)
    T_hf=np.array(mr['anchor_T_map_hf_world']);T_lio=np.array(binding['T_map_lio'])
    # All post-seed B2 attempted epochs (not selected on accepted maps or errors).
    # Exact LIO pose; bounded interpolation of HF and reference, no gap bridging.
    lio={x['stamp_ns']:pose(x['normalized_pose']) for x in read(h/'arm/lio-roster.json')}
    rows=[];excluded={};first,last=pr['first_map_factor_ns'],pr['last_map_factor_ns']
    for x in map(json.loads,(b2/'rows.jsonl').open()):
        if not x['attempted']:continue
        t=x['stamp_ns'];R,_=ref.at(t,150_000_000);HH,_=A.at(t,75_000_000);MM,_=B.at(t,75_000_000)
        why='qualified'
        if t not in lio:why='not_exact_common_LIO_epoch'
        elif R is None:why='reference_gap'
        elif HH is None or MM is None:why='HF_gap'
        excluded[why]=excluded.get(why,0)+1
        if why!='qualified':continue
        truth=R@np.linalg.inv(E())
        row=dict(source_ns=t,since_seed_s=(t-binding['seed_ns'])/1e9,phase='before_first_map' if t<first else ('after_last_map' if t>last else 'map_factor_span'),
            since_last_map_s=max(0,(t-last)/1e9),LIO=delta(T_lio@lio[t],truth),H=delta(T_hf@HH,truth),M=delta(T_hf@MM,truth))
        rows.append(row)
    assert rows and len(rows)==excluded['qualified']
    groups={}
    for group,rs in [('all',rows),('before_first_map',[v for v in rows if v['phase']=='before_first_map']),
        ('map_factor_span',[v for v in rows if v['phase']=='map_factor_span']),('after_last_map',[v for v in rows if v['phase']=='after_last_map']),
        ('outage_after_60s',[v for v in rows if v['since_last_map_s']>=60]),('outage_after_300s',[v for v in rows if v['since_last_map_s']>=300])]:
        groups[group]=dict(n=len(rs),**{k:dict(position_m=stats([v[k]['m'] for v in rs]),rotation_deg=stats([v[k]['deg'] for v in rs])) for k in ('LIO','H','M')})
    z=dict(stage='Map-4G-nominal-score',dataset=ds,arm=arm,b2_case=rr['map_case'],groups=groups,dispositions=excluded,
        map_factor_count=pr['map_factors'],last_map_factor_ns=last,after_last_map_factor_s=pr['after_last_map_factor_s'],
        reference_bracket_limit_ms=150,HF_bracket_limit_ms=75,exact_LIO_epoch=True,H_M_common_pre_factor_anchor=True,
        LIO_one_seed_native_binding=True,LIO_seed_pose_age_ns=binding['seed_age_ns'],no_trajectory_fit=True,
        physical_extrinsic_and_IMU_calibration_uncertified=True,nominal_reference_only=True,formal_accuracy=False,promotion=False)
    write(out/'per-epoch.json',rows);write(out/'report.json',z);print(z,flush=True)
if __name__=='__main__':
    mode,ds,arm,*a=sys.argv[1:]
    (pair if mode=='pair' else score)(ds,arm,*map(Path,a))
