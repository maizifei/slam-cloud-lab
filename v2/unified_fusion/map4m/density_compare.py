"""Shadow-only representation ablation; exact same scan and seed, no admission.
Oracle comparison and causal-seed comparison are deliberately separate jobs.
"""
import collections as C,json,sys,time
from pathlib import Path
import numpy as np
U=Path(__file__).resolve().parent.parent
sys.path[:0]=[str(U/'map4l'),str(U/'map2e')]
from seed_geometry import read,write,sha,oracle
from guard import GuardModels,solve_guard
from candidate import delta
def lines(p):return [json.loads(x) for x in p.open()]
def count_pair(a,b):
    assert len(a)==len(b) and len(a)>0
    n=len(a);old=sum(x=='accepted' for x in a);new=sum(x=='accepted' for x in b)
    return dict(count=n,baseline_accepted=old,candidate_accepted=new,retained=sum(x==y=='accepted' for x,y in zip(a,b)),
       lost=sum(x=='accepted' and y!='accepted' for x,y in zip(a,b)),added=sum(x!='accepted' and y=='accepted' for x,y in zip(a,b)),
       transitions={k:v for k,v in sorted(C.Counter(x+'->'+y for x,y in zip(a,b)).items())},
       baseline_coverage=old/n,candidate_coverage=new/n)
def oracle_mode(native,hinput,asset,ref,old,out):
    oracle(native,hinput,asset,ref,out)
    a=lines(old/'oracle-diagnostics.jsonl');b=lines(out/'oracle-diagnostics.jsonl')
    assert [(x['target_elapsed_s'],x['source_ns'],x['frame']) for x in a]==[(x['target_elapsed_s'],x['source_ns'],x['frame']) for x in b]
    result={}
    for name in ('reference_as_imu','reference_as_lidar'):
        z=[(x,y) for x,y in zip(a,b) if x['frame']==name];g=count_pair([x['geometry']['reason'] for x,y in z],[y['geometry']['reason'] for x,y in z])
        g.update(old_plane_fraction_median=float(np.median([x['guard_model_support']['plane_fraction'] for x,y in z])),
          candidate_plane_fraction_median=float(np.median([y['guard_model_support']['plane_fraction'] for x,y in z])))
        result[name]=g
    report=dict(stage='Map-4M-isolated-oracle-density',representation=read(asset/'map-report.json')['representation'],groups=result,identical_epochs_and_reference_hypotheses=True,
        no_pose_export=True,no_HF_admission=True,formal_accuracy=False,promotion=False)
    write(out/'density-report.json',report);print(json.dumps(report,indent=2))
def causal_mode(native,asset,prior,out):
    out.mkdir(parents=True,exist_ok=True);m=read(asset/'map-report.json');assert sha(asset/'map.pcd')==m['map_pcd_sha256']
    arm=prior/'arm';ap=read(arm/'anchor-plan.json');assert ap['map_sha256']==m['baseline_map_sha256']
    roster={x['stamp_ns']:x for x in read(native/'native-body-roster.json') if x['reason']=='qualified'}
    old=lines(arm/'run/producer.jsonl');rr=read(arm/'roster.json');assert len(old)==len(rr)==727 and [x['source_ns'] for x in old]==[x['source_ns'] for x in rr]
    model=GuardModels(asset/'map.pcd');rows=[];deltas=[];times=[];accepted=[]
    for x,z in zip(old,rr):
        assert 'geometry' in x and x['seed_lio_ns']==x['source_ns'] and x['source_scan_sha256']==z['scan_sha256']
        t=x['source_ns'];r=roster[t];p=native/'native_trace'/f"body-{r['index']}.xyz";assert sha(p)==r['native_body_sha256']==z['scan_sha256']
        xyz=np.fromfile(p,dtype='<f4').reshape(-1,3).astype(float);assert len(xyz)==r['points']
        v=np.array(x['seed_T_map_imu']);start=time.monotonic()
        T,g=solve_guard(model,xyz,v);dt=(time.monotonic()-start)*1e3;times.append(dt)
        y=dict(source_ns=t,baseline_reason=x['geometry']['reason'],candidate_reason=g['reason'],geometry=g,compute_ms=dt)
        if T is not None:
            accepted.append(t)
            if x['reason']=='published':
                a=delta(np.array(x['T_map_imu']),T);deltas.append(a);y['retained_pose_delta']=a
        rows.append(y)
    with (out/'matching.jsonl').open('w') as f:
        for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n')
    q=count_pair([x['baseline_reason'] for x in rows],[x['candidate_reason'] for x in rows])
    q.update(stage='Map-4M-causal-seed-density',representation=m['representation'],model=model.stats(),source_same_map_session=True,source_scans_and_causal_seeds_exact=True,
      prior_seeds_from_actual_M_runtime=True,reference_trajectory_absent=True,closed_loop_not_tested=True,compute_p95_ms=float(np.percentile(times,95)),
      candidate_edge_inclusive_outage_s=float(max(np.diff([ap['bootstrap_ns'],*accepted,read(arm/'bag-input.json')['/livox/imu']['header_ns'][-1]]))/1e9),
      retained_pose_disagreement_count=sum(v['position_m']>.3 or v['rotation_deg']>5 for v in deltas),
      retained_pose_position_p95_m=float(np.percentile([v['position_m'] for v in deltas],95)) if deltas else None,
      retained_pose_rotation_p95_deg=float(np.percentile([v['rotation_deg'] for v in deltas],95)) if deltas else None,
      formal_accuracy=False,promotion=False,hf_admission=False)
    write(out/'density-report.json',q);print(json.dumps(q,indent=2))
if __name__=='__main__':
    mode,*a=sys.argv[1:];{'oracle':oracle_mode,'causal':causal_mode}[mode](*map(Path,a))
